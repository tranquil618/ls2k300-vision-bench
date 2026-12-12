CROSS_COMPILE ?= loongarch64-linux-gnu-
CXX           := $(CROSS_COMPILE)g++
AS            := $(CROSS_COMPILE)as

# 默认开启 -O2 与 C++ 编译器进行公平的高水平对决
CXXFLAGS      := -O2 -Wall -std=c++11 -DPC_DEBUG
ASFLAGS       :=

TARGET        := vision_bench
CPP_SRCS      := benchmark_main.cpp Rot.cpp
ASM_SRCS      := otsu.S findline.S

all: $(TARGET)

$(TARGET): $(CPP_SRCS) $(ASM_SRCS)
	$(CXX) $(CXXFLAGS) $(CPP_SRCS) $(ASM_SRCS) -o $(TARGET) -lm

# 额外生成一个 -O0 未优化基准组，方便答辩展示三级阶梯对比
bench_o0: $(CPP_SRCS) $(ASM_SRCS)
	$(CXX) -O0 -std=c++11 -DPC_DEBUG $(CPP_SRCS) $(ASM_SRCS) -o vision_bench_O0 -lm

clean:
	rm -f $(TARGET) vision_bench_O0 *.o