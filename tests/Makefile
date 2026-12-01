# tests/Makefile —— 主机测试与仿真入口
#
#   make test   编译并运行 C 单元测试（含驱动编译检查）
#   make sim    运行 Python 闭环仿真（编码器模式 + 无传感器模式）
#   make all    全部跑一遍

CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=c11
FOC_DIR  = ../firmware/foc
DRV_DIR  = ../firmware/drivers
INCLUDES = -I$(FOC_DIR) -I$(DRV_DIR)

FOC_SRCS = $(FOC_DIR)/transforms.c $(FOC_DIR)/pi_controller.c \
           $(FOC_DIR)/current_loop.c $(FOC_DIR)/speed_loop.c \
           $(FOC_DIR)/observer.c $(FOC_DIR)/foc.c
DRV_SRCS = $(DRV_DIR)/pwm.c $(DRV_DIR)/adc.c $(DRV_DIR)/encoder.c

.PHONY: test sim all clean

test: test_foc
	./test_foc

test_foc: test_foc.c $(FOC_SRCS) $(DRV_SRCS) $(FOC_DIR)/../main.c
	$(CC) $(CFLAGS) $(INCLUDES) -o $@ test_foc.c $(FOC_SRCS) $(DRV_SRCS) -lm
	# 驱动与 main.c 主机编译检查（不链接进测试）
	$(CC) $(CFLAGS) $(INCLUDES) -c $(DRV_DIR)/pwm.c -o /tmp/pwm.o
	$(CC) $(CFLAGS) $(INCLUDES) -c $(DRV_DIR)/adc.c -o /tmp/adc.o
	$(CC) $(CFLAGS) $(INCLUDES) -c $(DRV_DIR)/encoder.c -o /tmp/encoder.o
	$(CC) $(CFLAGS) $(INCLUDES) -c $(FOC_DIR)/../main.c -o /tmp/main.o

sim:
	python3 test_foc.py
	python3 ../host_sim/run_closed_loop.py
	python3 ../host_sim/run_sensorless.py

all: test sim

clean:
	rm -f test_foc *.o
