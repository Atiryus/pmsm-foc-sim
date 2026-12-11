# Builds the PMSM simulation with gcc.
#   Windows (WinLibs/MinGW): mingw32-make test | sim | plots | clean
#   Linux / macOS:           make test | sim | plots | clean

CC       = gcc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra
INC      = -Isrc/plant -Isrc/control -Isrc/sim
PLANT    = src/plant/pmsm.c src/plant/inverter.c src/plant/sensors.c
CONTROL  = src/control/foc.c src/control/pi.c src/control/svpwm.c src/control/current_sense.c
BENCH    = src/sim/bench.c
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
SIM_VF       = $(BUILD)/sim_vf$(EXE)
SIM_FOC      = $(BUILD)/sim_foc$(EXE)
SIM_SENSING  = $(BUILD)/sim_sensing$(EXE)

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

$(SIM_VF): src/sim/sim_vf.c $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

$(SIM_FOC): src/sim/sim_foc.c $(CONTROL) $(BENCH) $(PLANT)
	$(MKDIR)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

test: $(TEST_PLANT) $(TEST_CONTROL) $(TEST_SENSING)
	$(RUN)test_plant$(EXE)
	$(RUN)test_control$(EXE)
	$(RUN)test_sensing$(EXE)

sim: $(SIM_VF) $(SIM_FOC) $(SIM_SENSING)

# Runs the scenarios and draws the figures in docs/
plots: $(SIM_VF) $(SIM_FOC) $(SIM_SENSING)
	$(RUN)sim_vf$(EXE) 750 > $(BUILD)/vf_750.csv
	$(RUN)sim_vf$(EXE) 1500 > $(BUILD)/vf_1500.csv
	$(RUN)sim_foc$(EXE) 1500 > $(BUILD)/foc_1500.csv
	$(PYTHON) tools/plot_vf.py $(BUILD)/vf_750.csv $(BUILD)/vf_1500.csv docs/vf_start.png
	$(PYTHON) tools/plot_foc.py $(BUILD)/vf_1500.csv $(BUILD)/foc_1500.csv docs/foc_vs_vf.png
	$(RUN)sim_sensing$(EXE) 300 0.3 > $(BUILD)/sensing_300.csv
	$(PYTHON) tools/plot_sensing.py $(BUILD)/sensing_300.csv docs/sensing_ripple.png

clean:
	$(RMDIR)

.PHONY: all test sim plots clean
