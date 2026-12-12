# Builds the PMSM simulation with gcc.
#   Windows (WinLibs/MinGW): mingw32-make test | sim | plots | clean
#   Linux / macOS:           make test | sim | plots | clean

CC       = gcc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra
INC      = -Isrc/plant -Isrc/control -Isrc/sim
PLANT    = src/plant/pmsm.c src/plant/inverter.c src/plant/sensors.c
CONTROL  = src/control/foc.c src/control/pi.c src/control/svpwm.c src/control/current_sense.c src/control/observer.c
BENCH    = src/sim/bench.c
IM       = src/plant/induction.c src/plant/inverter.c src/plant/dcbus.c src/control/vfd.c \
           src/control/protect.c src/control/svpwm.c src/sim/im_bench.c
BUILD    = build

ifeq ($(OS),Windows_NT)
  EXE     = .exe
  PYTHON ?= python
  RUN     = $(subst /,\,$(BUILD)/)
  MKDIR   = if not exist $(BUILD) mkdir $(BUILD)
  RMDIR   = if exist $(BUILD) rmdir /s /q $(BUILD)
else
  EXE     =
  PYTHON ?= python3
  RUN     = ./$(BUILD)/
  MKDIR   = mkdir -p $(BUILD)
  RMDIR   = rm -rf $(BUILD)
endif

TEST_PLANT   = $(BUILD)/test_plant$(EXE)
TEST_CONTROL = $(BUILD)/test_control$(EXE)
TEST_SENSING = $(BUILD)/test_sensing$(EXE)
TEST_SL      = $(BUILD)/test_sensorless$(EXE)
SIM_VF       = $(BUILD)/sim_vf$(EXE)
SIM_FOC      = $(BUILD)/sim_foc$(EXE)
SIM_SENSING  = $(BUILD)/sim_sensing$(EXE)
SIM_SL       = $(BUILD)/sim_sensorless$(EXE)
SIM_OBS      = $(BUILD)/sim_observer$(EXE)
TEST_IM      = $(BUILD)/test_induction$(EXE)
TEST_VFD     = $(BUILD)/test_vfd$(EXE)
SIM_VFD      = $(BUILD)/sim_vfd$(EXE)
TEST_PROT    = $(BUILD)/test_protect$(EXE)
SIM_PROT     = $(BUILD)/sim_protect$(EXE)

all: test sim

$(TEST_PLANT): tests/test_plant.c $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(TEST_CONTROL): tests/test_control.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(TEST_SENSING): tests/test_sensing.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_SENSING): src/sim/sim_sensing.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(TEST_SL): tests/test_sensorless.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_SL): src/sim/sim_sensorless.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_OBS): src/sim/sim_observer.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_VF): src/sim/sim_vf.c $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_FOC): src/sim/sim_foc.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(TEST_IM): tests/test_induction.c src/plant/induction.c
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(TEST_VFD): tests/test_vfd.c $(IM)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_VFD): src/sim/sim_vfd.c $(IM)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(TEST_PROT): tests/test_protect.c $(IM)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_PROT): src/sim/sim_protect.c $(IM)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

test: $(TEST_PLANT) $(TEST_CONTROL) $(TEST_SENSING) $(TEST_SL) $(TEST_IM) $(TEST_VFD) $(TEST_PROT)
	$(RUN)test_plant$(EXE)
	$(RUN)test_control$(EXE)
	$(RUN)test_sensing$(EXE)
	$(RUN)test_sensorless$(EXE)
	$(RUN)test_induction$(EXE)
	$(RUN)test_vfd$(EXE)
	$(RUN)test_protect$(EXE)

sim: $(SIM_VF) $(SIM_FOC) $(SIM_SENSING) $(SIM_SL) $(SIM_OBS) $(SIM_VFD) $(SIM_PROT)

# Runs the scenarios and draws the figures in docs/
plots: $(SIM_VF) $(SIM_FOC) $(SIM_SENSING) $(SIM_SL) $(SIM_OBS) $(SIM_VFD) $(SIM_PROT)
	$(RUN)sim_vf$(EXE) 750 > $(BUILD)/vf_750.csv
	$(RUN)sim_vf$(EXE) 1500 > $(BUILD)/vf_1500.csv
	$(RUN)sim_foc$(EXE) 1500 > $(BUILD)/foc_1500.csv
	$(PYTHON) tools/plot_vf.py $(BUILD)/vf_750.csv $(BUILD)/vf_1500.csv docs/vf_start.png
	$(PYTHON) tools/plot_foc.py $(BUILD)/vf_1500.csv $(BUILD)/foc_1500.csv docs/foc_vs_vf.png
	$(RUN)sim_sensing$(EXE) 300 0.3 > $(BUILD)/sensing_300.csv
	$(PYTHON) tools/plot_sensing.py $(BUILD)/sensing_300.csv docs/sensing_ripple.png
	$(RUN)sim_sensorless$(EXE) 1500 0.2 0.6 typical > $(BUILD)/sensorless_1500.csv
	$(RUN)sim_observer$(EXE) > $(BUILD)/observer_sweep.csv
	$(PYTHON) tools/plot_sensorless.py $(BUILD)/sensorless_1500.csv $(BUILD)/observer_sweep.csv docs/sensorless.png
	$(RUN)sim_vfd$(EXE) 5 1 5.03 1.5 plain > $(BUILD)/lo_plain.csv
	$(RUN)sim_vfd$(EXE) 5 1 5.03 1.5 boost12 > $(BUILD)/lo_boost12.csv
	$(RUN)sim_vfd$(EXE) 5 1 5.03 1.5 auto > $(BUILD)/lo_auto.csv
	$(RUN)sim_vfd$(EXE) 5 1 5.03 1.5 auto+slip > $(BUILD)/lo_auto+slip.csv
	$(RUN)sim_vfd$(EXE) 25 1 5.03 1.5 auto > $(BUILD)/mid_auto.csv
	$(RUN)sim_vfd$(EXE) 25 1 5.03 1.5 auto+slip > $(BUILD)/mid_auto+slip.csv
	$(RUN)sim_vfd$(EXE) 50 0.1 3 0 auto+slip 1 > $(BUILD)/fast_auto+slip.csv
	$(RUN)sim_vfd$(EXE) 50 0.1 3 0 auto+slip+limit 1 > $(BUILD)/fast_auto+slip+limit.csv
	$(PYTHON) tools/plot_vfd.py $(BUILD) docs/vfd.png
	$(RUN)sim_protect$(EXE) decel none > $(BUILD)/decel_none.csv
	$(RUN)sim_protect$(EXE) decel ovstall > $(BUILD)/decel_ovstall.csv
	$(RUN)sim_protect$(EXE) decel brake > $(BUILD)/decel_brake.csv
	$(RUN)sim_protect$(EXE) dip search > $(BUILD)/dip_search.csv
	$(RUN)sim_protect$(EXE) dip nosearch > $(BUILD)/dip_nosearch.csv
	$(PYTHON) tools/plot_protect.py $(BUILD) docs/protect.png

clean:
	$(RMDIR)

.PHONY: all test sim plots clean
