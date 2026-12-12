# ==============================================================================
# 文件名: findline.S
# 功能:   龙芯 2K300 (LoongArch 64) 纯汇编八邻域自适应爬线 + 边线逆透视查表
#         同时导出 asm_findline_left 与 asm_findline_right 两个底层算子
#
# C/C++ 调用声明:
#   extern "C" {
#       void asm_findline_left(int start_x, int start_y,
#                              const uint8_t *img_base,
#                              const float *inv_mapx, const float *inv_mapy,
#                              float pts[][2], int *out_num);
#       void asm_findline_right(int start_x, int start_y,
#                               const uint8_t *img_base,
#                               const float *inv_mapx, const float *inv_mapy,
#                               float pts[][2], int *out_num);
#   }
#
# 参数寄存器分配 (遵循 LoongArch LP64D ABI):
#   $a0 - start_x   (起始横坐标)
#   $a1 - start_y   (起始纵坐标)
#   $a2 - img_base  (Image_Used[240][320] 首地址)
#   $a3 - inv_mapx  (inv_mapx[240][320] 首地址)
#   $a4 - inv_mapy  (inv_mapy[240][320] 首地址)
#   $a5 - pts       (Left_Line / Right_Line[160][2] 输出数组首地址)
#   $a6 - out_num   (&Left_Num / &Right_Num 输出有效点数指针)
# ==============================================================================

.equ IMG_W,       320
.equ IMG_H,       240
.equ MAX_POINTS,  160
.equ HALF,        4               # Block_Size = 9 -> half = 4
.equ INV_AREA,    809             # (1 << 16) / (9 * 9) = 65536 / 81
.equ CLIP_VAL,    4               # Clip_Value = 4

# ==============================================================================
# 只读数据段：八邻域方向偏移 查找表 (dx, dy)
# ==============================================================================
.section .rodata
.align 2

dir_front_tbl:
    .word  0, -1                  # dir = 0 (上)
    .word  1,  0                  # dir = 1 (右)
    .word  0,  1                  # dir = 2 (下)
    .word -1,  0                  # dir = 3 (左)

dir_frontleft_tbl:
    .word -1, -1                  # dir = 0 (上) -> 左上
    .word  1, -1                  # dir = 1 (右) -> 右上
    .word  1,  1                  # dir = 2 (下) -> 右下
    .word -1,  1                  # dir = 3 (左) -> 左下

dir_frontright_tbl:
    .word  1, -1                  # dir = 0 (上) -> 右上
    .word  1,  1                  # dir = 1 (右) -> 右下
    .word -1,  1                  # dir = 2 (下) -> 左下
    .word -1, -1                  # dir = 3 (左) -> 左上

.section .text

# ==============================================================================
# 函数 1: asm_findline_left (左手自适应巡线 + 逆透视查表)
# ==============================================================================
.globl asm_findline_left
.type  asm_findline_left, @function

asm_findline_left:
    # 1. 保存 Callee-saved 寄存器 ($ra, $s0~$s8)
    addi.d  $sp, $sp, -80
    st.d    $ra, $sp, 0
    st.d    $s0, $sp, 8
    st.d    $s1, $sp, 16
    st.d    $s2, $sp, 24
    st.d    $s3, $sp, 32
    st.d    $s4, $sp, 40
    st.d    $s5, $sp, 48
    st.d    $s6, $sp, 56
    st.d    $s7, $sp, 64
    st.d    $s8, $sp, 72

    # 核心状态变量全部常驻寄存器 (主循环零栈内存访问)
    move    $s0, $a0              # $s0 = x
    move    $s1, $a1              # $s1 = y
    move    $s2, $zero            # $s2 = step = 0
    move    $s3, $zero            # $s3 = dir  = 0
    move    $s4, $zero            # $s4 = turn = 0
    move    $s5, $zero            # $s5 = local_sum = 0
    la.local $s7, dir_front_tbl     # $s7 = dir_front 表基址
    la.local $s8, dir_frontleft_tbl # $s8 = dir_frontleft 表基址

    # 2. 初始 9x9 窗口灰度总和计算 (dy: -4..+4, dx: -4..+4)
    addi.d  $t0, $s1, -4          # cur_y = y - 4
    addi.d  $t1, $s1, 5           # end_y = y + 5
    li.d    $t2, IMG_W

.L_left_init_sum_y:
    mul.d   $t3, $t0, $t2         # cur_y * 320
    add.d   $t3, $t3, $s0         # cur_y * 320 + x
    addi.d  $t3, $t3, -4          # cur_y * 320 + (x - 4)
    add.d   $t3, $a2, $t3         # 行起始像素指针

    # 展开读取连续 9 个像素并累加
    ld.bu   $t4, $t3, 0
    ld.bu   $t5, $t3, 1
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 2
    ld.bu   $t5, $t3, 3
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 4
    ld.bu   $t5, $t3, 5
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 6
    ld.bu   $t5, $t3, 7
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 8
    add.w   $s5, $s5, $t4

    addi.d  $t0, $t0, 1
    blt     $t0, $t1, .L_left_init_sum_y

    # 计算初始局部阈值: $s6 = ((local_sum * 809) >> 16) - 4
    li.w    $t0, INV_AREA
    mul.w   $s6, $s5, $t0
    srai.w  $s6, $s6, 16
    addi.w  $s6, $s6, -CLIP_VAL

    # 3. 八邻域爬线主循环 (条件: step < 160 && 5 < x < 315 && 5 < y < 235 && turn < 4)
.L_left_crawl_loop:
    li.d    $t0, MAX_POINTS
    bge     $s2, $t0, .L_left_crawl_done

    li.d    $t0, 5
    ble     $s0, $t0, .L_left_crawl_done
    li.d    $t1, 315
    bge     $s0, $t1, .L_left_crawl_done

    ble     $s1, $t0, .L_left_crawl_done
    li.d    $t1, 235
    bge     $s1, $t1, .L_left_crawl_done

    li.d    $t0, 4
    bge     $s4, $t0, .L_left_crawl_done

    # 读取 dir_front[dir] -> ($t0=dx_f, $t1=dy_f)
    slli.d  $t8, $s3, 3           # dir * 8 字节
    add.d   $t7, $s7, $t8
    ld.w    $t0, $t7, 0
    ld.w    $t1, $t7, 4

    # front_value = Image_Used[y + dy_f][x + dx_f]
    add.d   $t2, $s1, $t1
    li.d    $t4, IMG_W
    mul.d   $t2, $t2, $t4
    add.d   $t2, $t2, $s0
    add.d   $t2, $t2, $t0
    ldx.bu  $t2, $a2, $t2         # $t2 = front_value

    # 读取 dir_frontleft[dir] -> ($t3=dx_fl, $t4=dy_fl)
    add.d   $t7, $s8, $t8
    ld.w    $t3, $t7, 0
    ld.w    $t4, $t7, 4

    # frontleft_value = Image_Used[y + dy_fl][x + dx_fl]
    add.d   $t5, $s1, $t4
    li.d    $t6, IMG_W
    mul.d   $t5, $t5, $t6
    add.d   $t5, $t5, $s0
    add.d   $t5, $t5, $t3
    ldx.bu  $t5, $a2, $t5         # $t5 = frontleft_value

    # 分支 1: front_value < local_thres -> 撞墙，顺时针右转 dir = (dir + 1) & 3
    blt     $t2, $s6, .L_left_hit_wall

    # 分支 2: frontleft_value < local_thres -> 沿黑线直行 (dx_f, dy_f)
    blt     $t5, $s6, .L_left_step_front

    # 分支 3: 左前方也为白 -> 向左前方拐入 (dx_fl, dy_fl), dir = (dir + 3) & 3
    move    $t0, $t3
    move    $t1, $t4
    addi.w  $s3, $s3, 3
    andi    $s3, $s3, 3
    b       .L_left_move_and_map

.L_left_hit_wall:
    addi.w  $s3, $s3, 1
    andi    $s3, $s3, 3
    addi.w  $s4, $s4, 1           # turn++
    b       .L_left_crawl_loop

.L_left_step_front:
    # dx, dy 已经是 ($t0, $t1)

    # 4. 滑动窗口更新 local_sum ($s5) + 更新 (x, y) + 逆透视查表输出
.L_left_move_and_map:
    beqz    $t1, .L_left_check_dx
    li.d    $t6, IMG_W
    blt     $t1, $zero, .L_left_dy_neg

    # dy > 0: 减去 y-4 行，加上 y+5 行
    addi.d  $t2, $s1, -4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t2, $t2, -4
    add.d   $t2, $a2, $t2

    addi.d  $t3, $s1, 5
    mul.d   $t3, $t3, $t6
    add.d   $t3, $t3, $s0
    addi.d  $t3, $t3, -4
    add.d   $t3, $a2, $t3
    b       .L_left_update_row

.L_left_dy_neg:
    # dy < 0: 减去 y+4 行，加上 y-5 行
    addi.d  $t2, $s1, 4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t2, $t2, -4
    add.d   $t2, $a2, $t2

    addi.d  $t3, $s1, -5
    mul.d   $t3, $t3, $t6
    add.d   $t3, $t3, $s0
    addi.d  $t3, $t3, -4
    add.d   $t3, $a2, $t3

.L_left_update_row:
    li.d    $t4, 9
.L_left_row_loop:
    ld.bu   $t5, $t2, 0
    ld.bu   $t7, $t3, 0
    sub.w   $s5, $s5, $t5
    add.w   $s5, $s5, $t7
    addi.d  $t2, $t2, 1
    addi.d  $t3, $t3, 1
    addi.d  $t4, $t4, -1
    bnez    $t4, .L_left_row_loop

    add.d   $s1, $s1, $t1         # y += dy

.L_left_check_dx:
    beqz    $t0, .L_left_do_ipm_lookup
    li.d    $t6, IMG_W
    blt     $t0, $zero, .L_left_dx_neg

    # dx > 0: 减去 x-4 列，加上 x+5 列
    addi.d  $t2, $s1, -4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t3, $t2, 5
    addi.d  $t2, $t2, -4
    add.d   $t2, $a2, $t2
    add.d   $t3, $a2, $t3
    b       .L_left_update_col

.L_left_dx_neg:
    # dx < 0: 减去 x+4 列，加上 x-5 列
    addi.d  $t2, $s1, -4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t3, $t2, -5
    addi.d  $t2, $t2, 4
    add.d   $t2, $a2, $t2
    add.d   $t3, $a2, $t3

.L_left_update_col:
    li.d    $t4, 9
.L_left_col_loop:
    ld.bu   $t5, $t2, 0
    ld.bu   $t7, $t3, 0
    sub.w   $s5, $s5, $t5
    add.w   $s5, $s5, $t7
    add.d   $t2, $t2, $t6
    add.d   $t3, $t3, $t6
    addi.d  $t4, $t4, -1
    bnez    $t4, .L_left_col_loop

    add.d   $s0, $s0, $t0         # x += dx

.L_left_do_ipm_lookup:
    # 5. 核心逆透视查找表映射: pts[step][0/1] = inv_mapx/y[y][x]
    li.d    $t0, IMG_W
    mul.d   $t0, $s1, $t0
    add.d   $t0, $t0, $s0
    slli.d  $t0, $t0, 2           # 字节偏移 = (y * 320 + x) * 4

    ldx.w   $t1, $a3, $t0         # inv_mapx[y][x]
    ldx.w   $t2, $a4, $t0         # inv_mapy[y][x]

    slli.d  $t3, $s2, 3           # step * 8 字节
    add.d   $t3, $a5, $t3
    st.w    $t1, $t3, 0
    st.w    $t2, $t3, 4

    addi.w  $s2, $s2, 1           # step++
    move    $s4, $zero            # turn = 0
    li.w    $t0, INV_AREA
    mul.w   $s6, $s5, $t0
    srai.w  $s6, $s6, 16
    addi.w  $s6, $s6, -CLIP_VAL

    b       .L_left_crawl_loop

.L_left_crawl_done:
    st.w    $s2, $a6, 0           # *out_num = step

    # 6. 恢复现场并返回
    ld.d    $ra, $sp, 0
    ld.d    $s0, $sp, 8
    ld.d    $s1, $sp, 16
    ld.d    $s2, $sp, 24
    ld.d    $s3, $sp, 32
    ld.d    $s4, $sp, 40
    ld.d    $s5, $sp, 48
    ld.d    $s6, $sp, 56
    ld.d    $s7, $sp, 64
    ld.d    $s8, $sp, 72
    addi.d  $sp, $sp, 80
    jr      $ra


# ==============================================================================
# 函数 2: asm_findline_right (右手自适应巡线 + 逆透视查表)
# ==============================================================================
.globl asm_findline_right
.type  asm_findline_right, @function

asm_findline_right:
    # 1. 保存 Callee-saved 寄存器 ($ra, $s0~$s8)
    addi.d  $sp, $sp, -80
    st.d    $ra, $sp, 0
    st.d    $s0, $sp, 8
    st.d    $s1, $sp, 16
    st.d    $s2, $sp, 24
    st.d    $s3, $sp, 32
    st.d    $s4, $sp, 40
    st.d    $s5, $sp, 48
    st.d    $s6, $sp, 56
    st.d    $s7, $sp, 64
    st.d    $s8, $sp, 72

    # 核心状态变量全部常驻寄存器 (与左手版完全独立的寄存器上下文)
    move    $s0, $a0              # $s0 = x
    move    $s1, $a1              # $s1 = y
    move    $s2, $zero            # $s2 = step = 0
    move    $s3, $zero            # $s3 = dir  = 0
    move    $s4, $zero            # $s4 = turn = 0
    move    $s5, $zero            # $s5 = local_sum = 0
    la.local $s7, dir_front_tbl      # $s7 = dir_front 表基址
    la.local $s8, dir_frontright_tbl # $s8 = dir_frontright 表基址

    # 2. 初始 9x9 窗口灰度总和计算 (dy: -4..+4, dx: -4..+4)
    addi.d  $t0, $s1, -4          # cur_y = y - 4
    addi.d  $t1, $s1, 5           # end_y = y + 5
    li.d    $t2, IMG_W

.L_right_init_sum_y:
    mul.d   $t3, $t0, $t2         # cur_y * 320
    add.d   $t3, $t3, $s0         # cur_y * 320 + x
    addi.d  $t3, $t3, -4          # cur_y * 320 + (x - 4)
    add.d   $t3, $a2, $t3         # 行起始像素指针

    # 展开读取连续 9 个像素并累加
    ld.bu   $t4, $t3, 0
    ld.bu   $t5, $t3, 1
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 2
    ld.bu   $t5, $t3, 3
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 4
    ld.bu   $t5, $t3, 5
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 6
    ld.bu   $t5, $t3, 7
    add.w   $s5, $s5, $t4
    add.w   $s5, $s5, $t5

    ld.bu   $t4, $t3, 8
    add.w   $s5, $s5, $t4

    addi.d  $t0, $t0, 1
    blt     $t0, $t1, .L_right_init_sum_y

    # 计算初始局部阈值: $s6 = ((local_sum * 809) >> 16) - 4
    li.w    $t0, INV_AREA
    mul.w   $s6, $s5, $t0
    srai.w  $s6, $s6, 16
    addi.w  $s6, $s6, -CLIP_VAL

    # 3. 八邻域爬线主循环 (条件对齐原版: step < 160 && 4 < x < 316 && 4 < y < 236 && turn < 4)
.L_right_crawl_loop:
    li.d    $t0, MAX_POINTS
    bge     $s2, $t0, .L_right_crawl_done

    li.d    $t0, 4
    ble     $s0, $t0, .L_right_crawl_done
    li.d    $t1, 316
    bge     $s0, $t1, .L_right_crawl_done

    ble     $s1, $t0, .L_right_crawl_done
    li.d    $t1, 236
    bge     $s1, $t1, .L_right_crawl_done

    bge     $s4, $t0, .L_right_crawl_done

    # 读取 dir_front[dir] -> ($t0=dx_f, $t1=dy_f)
    slli.d  $t8, $s3, 3           # dir * 8 字节
    add.d   $t7, $s7, $t8
    ld.w    $t0, $t7, 0
    ld.w    $t1, $t7, 4

    # front_value = Image_Used[y + dy_f][x + dx_f]
    add.d   $t2, $s1, $t1
    li.d    $t4, IMG_W
    mul.d   $t2, $t2, $t4
    add.d   $t2, $t2, $s0
    add.d   $t2, $t2, $t0
    ldx.bu  $t2, $a2, $t2         # $t2 = front_value

    # 读取 dir_frontright[dir] -> ($t3=dx_fr, $t4=dy_fr)
    add.d   $t7, $s8, $t8
    ld.w    $t3, $t7, 0
    ld.w    $t4, $t7, 4

    # frontright_value = Image_Used[y + dy_fr][x + dx_fr]
    add.d   $t5, $s1, $t4
    li.d    $t6, IMG_W
    mul.d   $t5, $t5, $t6
    add.d   $t5, $t5, $s0
    add.d   $t5, $t5, $t3
    ldx.bu  $t5, $a2, $t5         # $t5 = frontright_value

    # 分支 1: front_value < local_thres -> 撞墙，逆时针左转 dir = (dir + 3) & 3
    blt     $t2, $s6, .L_right_hit_wall

    # 分支 2: frontright_value < local_thres -> 沿黑线直行 (dx_f, dy_f)
    blt     $t5, $s6, .L_right_step_front

    # 分支 3: 右前方也为白 -> 向右前方拐入 (dx_fr, dy_fr), dir = (dir + 1) & 3
    move    $t0, $t3
    move    $t1, $t4
    addi.w  $s3, $s3, 1
    andi    $s3, $s3, 3
    b       .L_right_move_and_map

.L_right_hit_wall:
    addi.w  $s3, $s3, 3
    andi    $s3, $s3, 3
    addi.w  $s4, $s4, 1           # turn++
    b       .L_right_crawl_loop

.L_right_step_front:
    # dx, dy 已经是 ($t0, $t1)

    # 4. 滑动窗口更新 local_sum ($s5) + 更新 (x, y) + 逆透视查表输出
.L_right_move_and_map:
    beqz    $t1, .L_right_check_dx
    li.d    $t6, IMG_W
    blt     $t1, $zero, .L_right_dy_neg

    # dy > 0: 减去 y-4 行，加上 y+5 行
    addi.d  $t2, $s1, -4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t2, $t2, -4
    add.d   $t2, $a2, $t2

    addi.d  $t3, $s1, 5
    mul.d   $t3, $t3, $t6
    add.d   $t3, $t3, $s0
    addi.d  $t3, $t3, -4
    add.d   $t3, $a2, $t3
    b       .L_right_update_row

.L_right_dy_neg:
    # dy < 0: 减去 y+4 行，加上 y-5 行
    addi.d  $t2, $s1, 4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t2, $t2, -4
    add.d   $t2, $a2, $t2

    addi.d  $t3, $s1, -5
    mul.d   $t3, $t3, $t6
    add.d   $t3, $t3, $s0
    addi.d  $t3, $t3, -4
    add.d   $t3, $a2, $t3

.L_right_update_row:
    li.d    $t4, 9
.L_right_row_loop:
    ld.bu   $t5, $t2, 0
    ld.bu   $t7, $t3, 0
    sub.w   $s5, $s5, $t5
    add.w   $s5, $s5, $t7
    addi.d  $t2, $t2, 1
    addi.d  $t3, $t3, 1
    addi.d  $t4, $t4, -1
    bnez    $t4, .L_right_row_loop

    add.d   $s1, $s1, $t1         # y += dy

.L_right_check_dx:
    beqz    $t0, .L_right_do_ipm_lookup
    li.d    $t6, IMG_W
    blt     $t0, $zero, .L_right_dx_neg

    # dx > 0: 减去 x-4 列，加上 x+5 列
    addi.d  $t2, $s1, -4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t3, $t2, 5
    addi.d  $t2, $t2, -4
    add.d   $t2, $a2, $t2
    add.d   $t3, $a2, $t3
    b       .L_right_update_col

.L_right_dx_neg:
    # dx < 0: 减去 x+4 列，加上 x-5 列
    addi.d  $t2, $s1, -4
    mul.d   $t2, $t2, $t6
    add.d   $t2, $t2, $s0
    addi.d  $t3, $t2, -5
    addi.d  $t2, $t2, 4
    add.d   $t2, $a2, $t2
    add.d   $t3, $a2, $t3

.L_right_update_col:
    li.d    $t4, 9
.L_right_col_loop:
    ld.bu   $t5, $t2, 0
    ld.bu   $t7, $t3, 0
    sub.w   $s5, $s5, $t5
    add.w   $s5, $s5, $t7
    add.d   $t2, $t2, $t6
    add.d   $t3, $t3, $t6
    addi.d  $t4, $t4, -1
    bnez    $t4, .L_right_col_loop

    add.d   $s0, $s0, $t0         # x += dx

.L_right_do_ipm_lookup:
    # 5. 核心逆透视查找表映射: pts[step][0/1] = inv_mapx/y[y][x]
    li.d    $t0, IMG_W
    mul.d   $t0, $s1, $t0
    add.d   $t0, $t0, $s0
    slli.d  $t0, $t0, 2           # 字节偏移 = (y * 320 + x) * 4

    ldx.w   $t1, $a3, $t0         # inv_mapx[y][x]
    ldx.w   $t2, $a4, $t0         # inv_mapy[y][x]

    slli.d  $t3, $s2, 3           # step * 8 字节
    add.d   $t3, $a5, $t3
    st.w    $t1, $t3, 0
    st.w    $t2, $t3, 4

    addi.w  $s2, $s2, 1           # step++
    move    $s4, $zero            # turn = 0
    li.w    $t0, INV_AREA
    mul.w   $s6, $s5, $t0
    srai.w  $s6, $s6, 16
    addi.w  $s6, $s6, -CLIP_VAL

    b       .L_right_crawl_loop

.L_right_crawl_done:
    st.w    $s2, $a6, 0           # *out_num = step

    # 6. 恢复现场并返回
    ld.d    $ra, $sp, 0
    ld.d    $s0, $sp, 8
    ld.d    $s1, $sp, 16
    ld.d    $s2, $sp, 24
    ld.d    $s3, $sp, 32
    ld.d    $s4, $sp, 40
    ld.d    $s5, $sp, 48
    ld.d    $s6, $sp, 56
    ld.d    $s7, $sp, 64
    ld.d    $s8, $sp, 72
    addi.d  $sp, $sp, 80
    jr      $ra