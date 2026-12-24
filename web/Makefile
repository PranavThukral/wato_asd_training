# Compiles the robot's own node sources, unchanged, against the small ROS stand-in in shim/.
#   make test    native build and tests (g++ or clang++)
#   make bench   random goals, 64 runs of five; fails on any contact or under 300 reached
#   make crowd   boxes dropped close to the robot, 64 runs; fails on any contact
#   make wasm    navigation.wasm for the browser (zig: pip install ziglang)
PYTHON ?= python3
CXX ?= g++
ZIG ?= zig
BUILD ?= build
ROBOT := ../src/robot
PACKAGES := costmap map_memory planner control
FLAGS := -std=c++20 -O2 -Wall -Wno-parentheses -include shim/prelude.hpp -Ishim -I$(BUILD) $(PACKAGES:%=-I$(ROBOT)/%/include)
CORES := $(foreach p,$(PACKAGES),$(ROBOT)/$(p)/src/$(p)_core.cpp)
HEADERS := $(wildcard shim/*.hpp shim/*/*.hpp shim/*/*/*.hpp *.hpp $(ROBOT)/*/include/*.hpp)
WASM := $(ZIG) c++ -target wasm32-wasi -mexec-model=reactor -fno-exceptions -fno-rtti -flto -Oz

.PHONY: all test bench crowd wasm clean
all: test wasm

$(BUILD)/generated.hpp: generate.py $(wildcard $(ROBOT)/*/config/params.yaml) ../src/gazebo/launch/robot_env.sdf
	$(PYTHON) generate.py $(BUILD)

# Each node keeps its own main(); renaming them lets all four live in one program.
$(BUILD)/native/%_node.o: $(ROBOT)/*/src/%_node.cpp $(BUILD)/generated.hpp $(HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(FLAGS) -Dmain=$*_main -c $< -o $@
$(BUILD)/wasm/%_node.o: $(ROBOT)/*/src/%_node.cpp $(BUILD)/generated.hpp $(HEADERS)
	@mkdir -p $(@D)
	$(WASM) $(FLAGS) -Oz -Dmain=$*_main -c $< -o $@

$(BUILD)/navigation_%: $(PACKAGES:%=$(BUILD)/native/%_node.o) $(CORES) simulation.cpp navigation_%.cpp
	$(CXX) $(FLAGS) $^ -o $@
test: $(BUILD)/navigation_test
	./$(BUILD)/navigation_test
bench: $(BUILD)/navigation_bench
	@seq 64 | xargs -P 8 -n 1 ./$< | awk '{ reached += $$2; contacts += $$6 } END { \
	  print "reached " reached " of " NR * 5 " random goals, " contacts " contacts"; \
	  exit NR != 64 || contacts > 0 || reached < 300 }'
crowd: $(BUILD)/navigation_crowd
	@seq 64 | xargs -P 8 -n 1 ./$< | awk '{ contacts += $$2 } END { \
	  print contacts + 0 " contacts in " NR " runs with boxes all round"; exit NR != 64 || contacts > 0 }'

$(BUILD)/navigation.wasm: $(PACKAGES:%=$(BUILD)/wasm/%_node.o) $(CORES) simulation.cpp bindings.cpp
	$(WASM) $(FLAGS) -Oz $^ -s -o $@
wasm: $(BUILD)/navigation.wasm

clean:
	rm -rf $(BUILD)
