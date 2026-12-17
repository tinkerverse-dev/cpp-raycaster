CXX ?= c++
CXXFLAGS ?= -std=c++20 -Wall -Wextra -Werror -O2 -Iinclude
SAN_CXXFLAGS ?= -std=c++20 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude

CORE_SRCS = src/textures.cpp src/raycaster.cpp
BIN_SRCS = $(CORE_SRCS) src/main.cpp
TEST_SRCS = $(CORE_SRCS) tests/test_main.cpp

.PHONY: all test sanitize clean

all: build/raycaster

build/raycaster: $(BIN_SRCS) include/raycaster.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(BIN_SRCS) -o build/raycaster

test: $(TEST_SRCS) include/raycaster.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(TEST_SRCS) -o build/test_raycaster
	./build/test_raycaster

sanitize: $(TEST_SRCS) include/raycaster.hpp
	@mkdir -p build
	$(CXX) $(SAN_CXXFLAGS) $(TEST_SRCS) -o build/test_raycaster_san
	./build/test_raycaster_san

clean:
	rm -rf build *.o *.dSYM *.ppm *.bmp
