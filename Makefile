# make            — hər şeyi qur
# make run        — DC idarəetmə ssenariləri (A–D) + qrafik (out/result.png)
# make bus        — bütün sistem: master + CAN + 4 DC + 2 step motor + qrafik (out/bus_result.png)
# make test       — protokol unit testləri
# make arm        — firmware-i STM32F407 (Cortex-M4F) üçün kompilyasiya et, ölçüləri göstər
# make host       — PC alətləri: node_emu (6 virtual node, real vaxt) və master_demo

CC      ?= gcc
ARM_CC  ?= arm-none-eabi-gcc

FW_DIRS := -Ifirmware -Ifirmware/can
# Firmware üçün sərt xəbərdarlıqlar: double-a gizli keçid (M4F-də yavaş) xəta sayılır.
FW_WARN := -Wall -Wextra -Wpedantic -Wconversion -Wdouble-promotion -Wfloat-conversion -Werror
FW_SRC  := firmware/motor_ctrl.c firmware/stepper_ctrl.c firmware/axis_dc.c firmware/axis_stepper.c \
           firmware/can/canproto.c firmware/can/can_node.c firmware/can/can_master.c
FW_HDR  := $(wildcard firmware/*.h firmware/can/*.h)
FW_OBJ  := $(patsubst firmware/%.c,build/fw/%.o,$(FW_SRC))
SIM_CFLAGS := -std=c11 -O2 -Wall -Wextra $(FW_DIRS)

.PHONY: all run bus test arm clean viewer host

all: build/sim build/bus_sim build/test_can

build/fw/%.o: firmware/%.c $(FW_HDR)
	@mkdir -p $(dir $@)
	$(CC) -std=c11 -O2 -fno-math-errno $(FW_WARN) $(FW_DIRS) -c $< -o $@

build/sim: build/fw/motor_ctrl.o sim/main.c sim/plant.c sim/plant.h
	$(CC) $(SIM_CFLAGS) -o $@ build/fw/motor_ctrl.o sim/main.c sim/plant.c -lm

build/bus_sim: $(FW_OBJ) sim/bus_sim.c sim/plant.c sim/stepper_plant.c sim/plant.h sim/stepper_plant.h
	$(CC) $(SIM_CFLAGS) -o $@ $(FW_OBJ) sim/bus_sim.c sim/plant.c sim/stepper_plant.c -lm

HOST_HDR := host/canif.h
build/node_emu: $(FW_OBJ) host/node_emu.c host/canif.c $(HOST_HDR) sim/plant.c sim/stepper_plant.c
	$(CC) $(SIM_CFLAGS) -Ihost -Isim -o $@ $(FW_OBJ) host/node_emu.c host/canif.c sim/plant.c sim/stepper_plant.c -lm

build/master_demo: $(FW_OBJ) host/master_demo.c host/canif.c $(HOST_HDR)
	$(CC) $(SIM_CFLAGS) -Ihost -o $@ $(FW_OBJ) host/master_demo.c host/canif.c -lm

host: build/node_emu build/master_demo

build/test_can: $(FW_OBJ) sim/test_can.c
	$(CC) $(SIM_CFLAGS) -o $@ $(FW_OBJ) sim/test_can.c -lm

run: build/sim
	./build/sim
	python3 sim/plot.py

bus: build/bus_sim
	./build/bus_sim
	python3 sim/plot_bus.py

viewer: build/bus_sim
	./build/bus_sim
	python3 sim/make_viewer.py

test: build/test_can
	./build/test_can

arm:
	@mkdir -p build/arm
	@for f in $(FW_SRC); do \
	    $(ARM_CC) -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
	        -std=c11 -O2 -fno-math-errno -ffunction-sections -fdata-sections $(FW_WARN) $(FW_DIRS) \
	        -c $$f -o build/arm/$$(basename $$f .c).o || exit 1; \
	done
	arm-none-eabi-size -t build/arm/*.o

clean:
	rm -rf build out
