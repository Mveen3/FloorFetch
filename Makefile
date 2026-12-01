CXX ?= c++
CXXFLAGS ?= -O2 -Wall -Wextra -Wpedantic

.PHONY: build test pilot
build: build/libfloorfetch.so
build/libfloorfetch.so: cpp/controller.cpp cpp/controller.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -std=c++17 -fPIC -shared $< -o $@
test: build
	python -m pytest -q
pilot: build
	python -m floorfetch benchmark --placements 1 --output runs/pilot

GTEST_PREFIX ?= $(if $(CONDA_PREFIX),$(CONDA_PREFIX),/usr)
build/controller_tests: cpp/controller.cpp cpp/controller_test.cpp cpp/controller.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -std=c++17 -I$(GTEST_PREFIX)/include $(filter %.cpp,$^) -L$(GTEST_PREFIX)/lib -Wl,-rpath,$(GTEST_PREFIX)/lib -lgtest_main -lgtest -pthread -o $@
.PHONY: test-native
test-native: build/controller_tests
	./build/controller_tests
test: test-native
