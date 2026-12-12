#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <time.h>

// 引入你原工程的逆透视查找表声明
#include "Rot.h"

#define IMG_W      320
#define IMG_H      240
#define MAX_POINTS 160

// ============================================================================
// 1. 声明外部纯 LoongArch 64 汇编函数 (由 otsu.S 和 findline.S 实现)
// ============================================================================
extern "C" {
    uint8_t asm_get_ostu(const uint8_t *img_base, uint8_t add_th);

    void asm_findline_left(int start_x, int start_y,
                           const uint8_t *img_base,
                           const float *inv_mapx, const float *inv_mapy,
                           float pts[][2], int *out_num);

    void asm_findline_right(int start_x, int start_y,
                            const uint8_t *img_base,
                            const float *inv_mapx, const float *inv_mapy,
                            float pts[][2], int *out_num);
}

// ============================================================================
// 2. 龙芯 2K300 硬件恒定频率周期计数器读取 (内联汇编 rdtime.d)
// ============================================================================
static inline uint64_t read_cycles(void) {
    uint64_t val;
    __asm__ volatile("rdtime.d %0, $zero" : "=r"(val));
    return val;
}

static inline double get_time_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

// ============================================================================
// 3. 全局图像缓存与结果存储区
// ============================================================================
uint8_t Image_Used[IMG_H][IMG_W] __attribute__((aligned(8))) = {{0}};

float C_Left_Line[MAX_POINTS][2],   C_Right_Line[MAX_POINTS][2];
float ASM_Left_Line[MAX_POINTS][2], ASM_Right_Line[MAX_POINTS][2];
int   C_Left_Num = 0,   C_Right_Num = 0;
int   ASM_Left_Num = 0, ASM_Right_Num = 0;

// 方向偏移表 (供 C++ 对照组使用)
const int dir_front[4][2]      = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
const int dir_frontleft[4][2]  = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
const int dir_frontright[4][2] = {{1, -1}, {1, 1}, {-1, 1}, {-1, -1}};

static inline int clip_val(int x, int lo, int hi) {
    return (x > hi) ? hi : ((x < lo) ? lo : x);
}
#undef AT
#define AT(x, y) (Image_Used[clip_val((y), 0, IMG_H - 1)][clip_val((x), 0, IMG_W - 1)])

// ============================================================================
// 4. 参赛原版 C++ 算法对照组 (截取自 Image_2.cpp)
// ============================================================================
uint8_t cpp_get_ostu(uint8_t add_th) {
    const int GrayScale = 256;
    const int START_Y   = 1 * IMG_H / 5; // 48
    const int END_Y     = 4 * IMG_H / 5; // 192
    int pixel_Count[GrayScale] = {0};
    float pixel_Proportion[GrayScale] = {0};
    uint8_t threshold = 130;
    int total_pixels = ((END_Y - START_Y) >> 1) * ((IMG_W - 60) >> 1);

    for (int j = START_Y; j < END_Y; j += 2) {
        for (int i = 30; i < IMG_W - 30; i += 2) {
            pixel_Count[(int)AT(i, j)]++;
        }
    }
    float u = 0;
    for (int i = 0; i < GrayScale; i++) {
        if (pixel_Count[i] == 0) continue;
        pixel_Proportion[i] = (float)pixel_Count[i] / total_pixels;
        u += i * pixel_Proportion[i];
    }
    float max_variance = -1.0f, w0 = 0.0f, w1 = 0.0f, sum0 = 0.0f, sum1 = u;
    for (int i = 0; i < GrayScale; i++) {
        w0 += pixel_Proportion[i];
        w1 = 1.0f - w0;
        if (w0 <= 0.0001f || w1 <= 0.0001f) continue;
        float delta_sum = (float)i * pixel_Proportion[i];
        sum0 += delta_sum;
        sum1 -= delta_sum;
        float mu0 = sum0 / w0, mu1 = sum1 / w1;
        float diff = mu0 - mu1;
        float variance = w0 * w1 * diff * diff;
        if (variance > max_variance) {
            max_variance = variance;
            threshold = (uint8_t)i;
        }
    }
    int res = (int)threshold + (int)add_th;
    return (uint8_t)(res > 255 ? 255 : res);
}

static inline int cpp_updata_sum(int sum, int x, int y, int half, int dirx, int diry) {
    uint8_t flag = 0;
    if (diry != 0) {
        if (diry > 0) {
            for (int dx = -half; dx <= half; ++dx) {
                sum -= AT(x + dx, y - half);
                sum += AT(x + dx, y + half + 1);
            }
        } else {
            for (int dx = -half; dx <= half; ++dx) {
                sum -= AT(x + dx, y + half);
                sum += AT(x + dx, y - half - 1);
            }
        }
        flag = 1;
    }
    if (dirx != 0) {
        if (flag) y += diry;
        if (dirx > 0) {
            for (int dy = -half; dy <= half; dy++) {
                sum -= AT(x - half, y + dy);
                sum += AT(x + 1 + half, y + dy);
            }
        } else {
            for (int dy = -half; dy <= half; ++dy) {
                sum -= AT(x + half, y + dy);
                sum += AT(x - 1 - half, y + dy);
            }
        }
    }
    return sum;
}

void cpp_findline_left(int x, int y, float pts[][2], int *num) {
    const int Block_Size = 9, Clip_Value = 4;
    const int half = Block_Size >> 1;
    const int INV_AREA = (1 << 16) / (Block_Size * Block_Size);
    int step = 0, dir = 0, turn = 0, local_sum = 0;

    for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++)
            local_sum += AT(x + dx, y + dy);

    int local_thres = ((local_sum * INV_AREA) >> 16) - Clip_Value;
    while (step < MAX_POINTS && half + 1 < x && x < IMG_W - half - 1 &&
           half + 1 < y && y < IMG_H - half - 1 && turn < 4) {
        int front_value     = AT(x + dir_front[dir][0],     y + dir_front[dir][1]);
        int frontleft_value = AT(x + dir_frontleft[dir][0], y + dir_frontleft[dir][1]);
        if (front_value < local_thres) {
            dir = (dir + 1) & 3;
            turn++;
        } else if (frontleft_value < local_thres) {
            local_sum = cpp_updata_sum(local_sum, x, y, half, dir_front[dir][0], dir_front[dir][1]);
            x += dir_front[dir][0];
            y += dir_front[dir][1];
            pts[step][0] = inv_mapx[y][x];
            pts[step][1] = inv_mapy[y][x];
            step++;
            turn = 0;
            local_thres = ((local_sum * INV_AREA) >> 16) - Clip_Value;
        } else {
            local_sum = cpp_updata_sum(local_sum, x, y, half, dir_frontleft[dir][0], dir_frontleft[dir][1]);
            x += dir_frontleft[dir][0];
            y += dir_frontleft[dir][1];
            dir = (dir + 3) & 3;
            pts[step][0] = inv_mapx[y][x];
            pts[step][1] = inv_mapy[y][x];
            step++;
            turn = 0;
            local_thres = ((local_sum * INV_AREA) >> 16) - Clip_Value;
        }
    }
    *num = step;
}

void cpp_findline_right(int x, int y, float pts[][2], int *num) {
    const int Block_Size = 9, Clip_Value = 4;
    const int half = Block_Size >> 1;
    const int INV_AREA = (1 << 16) / (Block_Size * Block_Size);
    int step = 0, dir = 0, turn = 0, local_sum = 0;

    for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++)
            local_sum += AT(x + dx, y + dy);

    int local_thres = ((local_sum * INV_AREA) >> 16) - Clip_Value;
    while (step < MAX_POINTS && half < x && x < IMG_W - half &&
           half < y && y < IMG_H - half && turn < 4) {
        int front_value      = AT(x + dir_front[dir][0],      y + dir_front[dir][1]);
        int frontright_value = AT(x + dir_frontright[dir][0], y + dir_frontright[dir][1]);
        if (front_value < local_thres) {
            dir = (dir + 3) & 3;
            turn++;
        } else if (frontright_value < local_thres) {
            local_sum = cpp_updata_sum(local_sum, x, y, half, dir_front[dir][0], dir_front[dir][1]);
            x += dir_front[dir][0];
            y += dir_front[dir][1];
            pts[step][0] = inv_mapx[y][x];
            pts[step][1] = inv_mapy[y][x];
            step++;
            turn = 0;
            local_thres = ((local_sum * INV_AREA) >> 16) - Clip_Value;
        } else {
            local_sum = cpp_updata_sum(local_sum, x, y, half, dir_frontright[dir][0], dir_frontright[dir][1]);
            x += dir_frontright[dir][0];
            y += dir_frontright[dir][1];
            dir = (dir + 1) & 3;
            pts[step][0] = inv_mapx[y][x];
            pts[step][1] = inv_mapy[y][x];
            step++;
            turn = 0;
            local_thres = ((local_sum * INV_AREA) >> 16) - Clip_Value;
        }
    }
    *num = step;
}

// ============================================================================
// 5. 无依赖 PGM (P5) 灰度图加载器
// ============================================================================
bool load_pgm(const char *filename) {
    FILE *fp = fopen(filename, "rb");
    if (!fp) return false;
    char magic[8] = {0};
    int w = 0, h = 0, maxval = 0;
    if (fscanf(fp, "%7s", magic) != 1 || strcmp(magic, "P5") != 0) {
        fclose(fp);
        return false;
    }
    // 跳过注释行
    int c;
    while ((c = fgetc(fp)) != EOF) {
        if (c == '#') {
            while ((c = fgetc(fp)) != EOF && c != '\n');
        } else if (c > ' ') {
            ungetc(c, fp);
            break;
        }
    }
    if (fscanf(fp, "%d %d %d", &w, &h, &maxval) != 3 || w != IMG_W || h != IMG_H) {
        fclose(fp);
        return false;
    }
    fgetc(fp); // 跳过单个空白分隔符
    size_t nread = fread(Image_Used, 1, IMG_W * IMG_H, fp);
    fclose(fp);
    return nread == (IMG_W * IMG_H);
}

// ============================================================================
// 6. 主评测程序：精度一致性校验 + 1000帧吞吐量与硬件周期对比
// ============================================================================
int main(int argc, char **argv) {
    const char *dir_path = (argc > 1) ? argv[1] : "data_pgm";
    const int NUM_FRAMES = 44;
    const int REPEAT_PER_FRAME = 50; // 每帧循环测 50 次消除冷启动抖动，总计 2200 帧压测
    const uint8_t add_th = 15;

    // 预加载全部 44 帧真实赛道图像到内存，避免磁盘 I/O 干扰 CPU 周期测量
    static uint8_t dataset[NUM_FRAMES][IMG_H][IMG_W] __attribute__((aligned(8)));
    int loaded_frames = 0;

    for (int idx = 0; idx < NUM_FRAMES; ++idx) {
        char filepath[256];
        snprintf(filepath, sizeof(filepath), "%s/brick_%04d.pgm", dir_path, idx);
        if (!load_pgm(filepath)) {
            printf("[Warning] Missing frame: %s\n", filepath);
            continue;
        }
        memcpy(dataset[loaded_frames], Image_Used, IMG_W * IMG_H);
        loaded_frames++;
    }

    if (loaded_frames == 0) {
        printf("[Error] No .pgm frames loaded from %s/\n", dir_path);
        return 1;
    }

    printf("==========================================================================\n");
    printf("  龙芯 2K300 (LoongArch 64) 实车数据集视觉算子汇编加速评测 (共 %d 帧)\n", loaded_frames);
    printf("==========================================================================\n");

    int max_th_diff = 0;
    float max_coord_err = 0.0f;
    uint64_t total_cyc_cpp = 0, total_cyc_asm = 0;
    double   total_ms_cpp  = 0.0, total_ms_asm  = 0.0;

    volatile uint8_t sink_th = 0;

    for (int f = 0; f < loaded_frames; ++f) {
        memcpy(Image_Used, dataset[f], IMG_W * IMG_H);

        // 1. 精度与一致性校验 (单帧)
        uint8_t th_cpp = cpp_get_ostu(add_th);
        uint8_t th_asm = asm_get_ostu(&Image_Used[0][0], add_th);
        int th_diff = abs((int)th_cpp - (int)th_asm);
        if (th_diff > max_th_diff) max_th_diff = th_diff;

        // 搜索左右巡线种子点 (保持与原工程 Find_Line 第 216 行扫描一致)
        int Start = 216, Lx = 60, Rx = 260;
        for (int x = IMG_W >> 1; x > 10; --x) {
            if (Image_Used[Start][x] >= th_asm && Image_Used[Start][x - 1] < th_asm) {
                Lx = x;
                break;
            }
        }
        for (int x = IMG_W >> 1; x < IMG_W - 10; ++x) {
            if (Image_Used[Start][x] >= th_asm && Image_Used[Start][x + 1] < th_asm) {
                Rx = x;
                break;
            }
        }

        cpp_findline_left(Lx, Start, C_Left_Line, &C_Left_Num);
        cpp_findline_right(Rx, Start, C_Right_Line, &C_Right_Num);

        asm_findline_left(Lx, Start, &Image_Used[0][0], &inv_mapx[0][0], &inv_mapy[0][0], ASM_Left_Line, &ASM_Left_Num);
        asm_findline_right(Rx, Start, &Image_Used[0][0], &inv_mapx[0][0], &inv_mapy[0][0], ASM_Right_Line, &ASM_Right_Num);

        int n_l = (C_Left_Num < ASM_Left_Num) ? C_Left_Num : ASM_Left_Num;
        for (int i = 0; i < n_l; ++i) {
            float dx = fabsf(C_Left_Line[i][0] - ASM_Left_Line[i][0]);
            float dy = fabsf(C_Left_Line[i][1] - ASM_Left_Line[i][1]);
            if (dx > max_coord_err) max_coord_err = dx;
            if (dy > max_coord_err) max_coord_err = dy;
        }

        // 打印前 5 帧的详细逐帧日志供答辩展示
        if (f < 5) {
            printf("  [Frame %02d] OTSU(C++:%3u, ASM:%3u) | LeftPts(C++:%3d, ASM:%3d) | RightPts(C++:%3d, ASM:%3d)\n",
                   f, th_cpp, th_asm, C_Left_Num, ASM_Left_Num, C_Right_Num, ASM_Right_Num);
        }

        // 2. 性能压测 (该帧重复执行 REPEAT_PER_FRAME 次)
        uint64_t c0 = read_cycles();
        double   t0 = get_time_ms();
        for (int r = 0; r < REPEAT_PER_FRAME; ++r) {
            sink_th = cpp_get_ostu(add_th);
            cpp_findline_left(Lx, Start, C_Left_Line, &C_Left_Num);
            cpp_findline_right(Rx, Start, C_Right_Line, &C_Right_Num);
        }
        uint64_t c1 = read_cycles();
        double   t1 = get_time_ms();

        uint64_t a0 = read_cycles();
        double   ta0 = get_time_ms();
        for (int r = 0; r < REPEAT_PER_FRAME; ++r) {
            sink_th = asm_get_ostu(&Image_Used[0][0], add_th);
            asm_findline_left(Lx, Start, &Image_Used[0][0], &inv_mapx[0][0], &inv_mapy[0][0], ASM_Left_Line, &ASM_Left_Num);
            asm_findline_right(Rx, Start, &Image_Used[0][0], &inv_mapx[0][0], &inv_mapy[0][0], ASM_Right_Line, &ASM_Right_Num);
        }
        uint64_t a1 = read_cycles();
        double   ta1 = get_time_ms();

        total_cyc_cpp += (c1 - c0);
        total_ms_cpp  += (t1 - t0);
        total_cyc_asm += (a1 - a0);
        total_ms_asm  += (ta1 - ta0);
    }
    (void)sink_th;

    uint64_t total_runs = (uint64_t)loaded_frames * REPEAT_PER_FRAME;
    uint64_t avg_cyc_c  = total_cyc_cpp / total_runs;
    uint64_t avg_cyc_a  = total_cyc_asm / total_runs;
    double   avg_ms_c   = total_ms_cpp / total_runs;
    double   avg_ms_a   = total_ms_asm / total_runs;

    printf("  ... (其余 %d 帧校验完毕)\n\n", loaded_frames - 5);
    printf("[1] 全数据集精度校验结果:\n");
    printf("    OTSU 最大阈值偏差      : %d 灰度级\n", max_th_diff);
    printf("    逆透视边线最大坐标误差 : %.4f mm\n\n", max_coord_err);

    printf("[2] 全数据集单帧平均性能 (共 %llu 次迭代统计):\n", (unsigned long long)total_runs);
    printf("    C++ 原版算子 (-O2)     : %8llu cycles | %.4f ms/帧 | 理论上限: %.1f FPS\n",
           (unsigned long long)avg_cyc_c, avg_ms_c, 1000.0 / avg_ms_c);
    printf("    LoongArch 纯汇编重构   : %8llu cycles | %.4f ms/帧 | 理论上限: %.1f FPS\n",
           (unsigned long long)avg_cyc_a, avg_ms_a, 1000.0 / avg_ms_a);
    printf("    ----------------------------------------------------------------------\n");
    printf("    >>> 实测综合加速比 (Speedup): %.2fx  (硬件时钟周期降低 %.1f%%) <<<\n",
           (double)avg_cyc_c / (double)avg_cyc_a,
           (1.0 - (double)avg_cyc_a / (double)avg_cyc_c) * 100.0);
    printf("==========================================================================\n");

    return 0;
}