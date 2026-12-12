# ==============================================================================
# 文件名: otsu.S
# 功能:   龙芯 2K300 (LoongArch 64) 纯汇编大津法 (OTSU) 全局阈值计算
#         严格对齐 Image_2.cpp 中的 get_OSTU 采样区域与算法逻辑[cite: 9]
#
# C/C++ 调用声明:
#   extern "C" uint8_t asm_get_ostu(const uint8_t *img_base, uint8_t add_th);
#
# 参数与返回值 (遵循 LoongArch LP64D ABI):
#   $a0 (输入) - Image_Used[240][320] 首地址 (8字节对齐)
#   $a1 (输入) - 阈值补偿偏移量 add_th (对应 OSTU_threshold_Add / add_TH)[cite: 2, 9]
#   $a0 (输出) - 最终二值化阈值 (uint8_t, 限幅 0~255)
# ==============================================================================

# 图像尺寸与采样窗口常量 (严格对齐 Image_2.cpp)[cite: 9, 10]
.equ IMG_W,        320
.equ IMG_H,        240
.equ START_Y,      48          # 1 * IMG_H / 5
.equ END_Y,        192         # 4 * IMG_H / 5
.equ START_X,      30
.equ END_X,        290         # IMG_W - 30
.equ STEP,         2
.equ TOTAL_PIXELS, 9360        # ((192 - 48) >> 1) * ((290 - 30) >> 1) = 72 * 130

# ==============================================================================
# 未初始化数据段 (.bss)：存放 256 级灰度直方图统计数组
# ==============================================================================
.section .bss
.align 3                       # 8字节边界对齐，支持 st.d / ld.d 宽总线访存
hist_array:
    .space 1024                # 256 * sizeof(uint32_t) = 1024 字节

# ==============================================================================
# 代码段 (.text)
# ==============================================================================
.section .text
.globl asm_get_ostu
.type  asm_get_ostu, @function

asm_get_ostu:
    # --------------------------------------------------------------------------
    # 1. 保存 Callee-saved 寄存器 ($ra, $s0~$s4)
    # --------------------------------------------------------------------------
    addi.d  $sp, $sp, -48
    st.d    $ra, $sp, 0
    st.d    $s0, $sp, 8
    st.d    $s1, $sp, 16
    st.d    $s2, $sp, 24
    st.d    $s3, $sp, 32
    st.d    $s4, $sp, 40

    move    $s0, $a0           # $s0 = img_base (图像内存首地址)
    move    $s1, $a1           # $s1 = add_th   (阈值附加偏置)
    la.local $s2, hist_array   # $s2 = hist_array 基址

    # --------------------------------------------------------------------------
    # 2. 64位访存合并 + 4路循环展开清零直方图 (每次清零 32 字节，仅需 32 次迭代)
    # --------------------------------------------------------------------------
    move    $t0, $s2           # 写指针游标
    addi.d  $t1, $s2, 1024     # 结束边界地址
.L_otsu_clear_hist:
    st.d    $zero, $t0, 0
    st.d    $zero, $t0, 8
    st.d    $zero, $t0, 16
    st.d    $zero, $t0, 24
    addi.d  $t0, $t0, 32
    blt     $t0, $t1, .L_otsu_clear_hist

    # --------------------------------------------------------------------------
    # 3. 步长降采样统计灰度直方图，同步累加全采样区灰度总和 $s3
    #    (一趟遍历同时完成直方图与总灰度求值，省去后续浮点总均值遍历)
    # --------------------------------------------------------------------------
    move    $s3, $zero         # $s3 = sum_total (所有采样像素灰度总和)
    li.d    $t0, START_Y       # $t0 = 外层行号 y = 48
    li.d    $t1, END_Y         # $t1 = 192
    li.d    $t2, IMG_W         # $t2 = 320

.L_otsu_loop_y:
    mul.d   $t3, $t0, $t2      # y * 320
    add.d   $t3, $s0, $t3      # 当前行首地址 &Image_Used[y][0]
    addi.d  $t4, $t3, START_X  # 行内起始指针 &Image_Used[y][30]
    addi.d  $t5, $t3, END_X    # 行内结束指针 &Image_Used[y][290]

.L_otsu_loop_x:
    ld.bu   $t6, $t4, 0        # 读取无符号 8-bit 灰度值 val (0~255)
    add.d   $s3, $s3, $t6      # 累加至全局灰度总和 sum_total

    slli.d  $t7, $t6, 2        # val * 4 (转换为 uint32_t 字节偏移)
    add.d   $t7, $s2, $t7      # &hist_array[val]
    ld.w    $t8, $t7, 0        # 读取当前灰度级计数
    addi.w  $t8, $t8, 1        # 计数 + 1
    st.w    $t8, $t7, 0        # 写回直方图

    addi.d  $t4, $t4, STEP     # x += 2
    blt     $t4, $t5, .L_otsu_loop_x

    addi.d  $t0, $t0, STEP     # y += 2
    blt     $t0, $t1, .L_otsu_loop_y

    # --------------------------------------------------------------------------
    # 4. 纯整数大津法类间方差寻优 (遍历灰度级 i = 0 ~ 255)
    #    整数等价判别式: var = (sum_total * w0 - sum0 * N)^2 / (w0 * w1)
    #    彻底消除原版 C++ 循环中的全部浮点转换与浮点除法开销
    # --------------------------------------------------------------------------
    move    $t0, $zero         # $t0 = 灰度级游标 i (0~255)
    li.d    $t1, 256           # 循环上限 256
    move    $t2, $zero         # $t2 = w0 (背景累计像素数)
    move    $t3, $zero         # $t3 = sum0 (背景累计灰度总和)
    li.d    $t4, TOTAL_PIXELS  # $t4 = N (采样总像素数 9360)
    move    $s4, $zero         # $s4 = max_variance (历史最大类间方差指标)
    li.d    $a0, 130           # $a0 = best_thresh (默认初始阈值 130)[cite: 9]

.L_otsu_search:
    slli.d  $t5, $t0, 2        # i * 4
    add.d   $t5, $s2, $t5
    ld.wu   $t6, $t5, 0        # $t6 = hist_array[i]
    beqz    $t6, .L_otsu_next  # 若该灰度级计数为 0，直接跳过

    add.d   $t2, $t2, $t6      # w0 += hist_array[i]
    sub.d   $t7, $t4, $t2      # $t7 = w1 = N - w0 (前景累计像素数)
    beqz    $t7, .L_otsu_done  # 若 w1 == 0，后续灰度级均无像素，提前结束

    mul.d   $t8, $t0, $t6      # i * hist_array[i]
    add.d   $t3, $t3, $t8      # sum0 += i * hist_array[i]

    # 计算类间方差分子与分母
    mul.d   $t8, $s3, $t2      # sum_total * w0
    mul.d   $t6, $t3, $t4      # sum0 * N
    sub.d   $t8, $t8, $t6      # diff = sum_total * w0 - sum0 * N
    mul.d   $t8, $t8, $t8      # diff^2 (64位整数最大约 2.2e12，远小于 2^64 溢出上限)
    mul.d   $t6, $t2, $t7      # w0 * w1
    div.du  $t8, $t8, $t6      # $t8 = 当前灰度级 i 对应的类间方差 var

    # 无分支最大值更新 (Branchless Max Update，消除分支预测失败惩罚)
    sltu    $t6, $s4, $t8      # 若 max_variance < var，则 $t6 = 1，否则 $t6 = 0
    masknez $s4, $s4, $t6      # 若 $t6 != 0，清零旧 max_variance
    maskeqz $t5, $t8, $t6      # 若 $t6 == 0，清零新 var
    or      $s4, $s4, $t5      # $s4 = max(max_variance, var)

    masknez $a0, $a0, $t6      # 若 $t6 != 0，清零旧 best_thresh
    maskeqz $t5, $t0, $t6      # 若 $t6 == 0，清零当前灰度 i
    or      $a0, $a0, $t5      # $a0 = 更新后的 best_thresh

.L_otsu_next:
    addi.d  $t0, $t0, 1
    blt     $t0, $t1, .L_otsu_search

.L_otsu_done:
    # --------------------------------------------------------------------------
    # 5. 叠加补偿偏移量 add_th 并饱和限幅至 [0, 255]
    # --------------------------------------------------------------------------
    add.d   $a0, $a0, $s1      # threshold + add_th
    li.d    $t0, 255
    slt     $t1, $t0, $a0      # 若 255 < result，则 $t1 = 1
    masknez $a0, $a0, $t1
    maskeqz $t0, $t0, $t1
    or      $a0, $a0, $t0      # 饱和钳位至 255

    # --------------------------------------------------------------------------
    # 6. 恢复现场并返回 ($a0 携带最终阈值)
    # --------------------------------------------------------------------------
    ld.d    $ra, $sp, 0
    ld.d    $s0, $sp, 8
    ld.d    $s1, $sp, 16
    ld.d    $s2, $sp, 24
    ld.d    $s3, $sp, 32
    ld.d    $s4, $sp, 40
    addi.d  $sp, $sp, 48
    jr      $ra

# 声明无需可执行栈，消除链接器安全警告
.section .note.GNU-stack,"",@progbits