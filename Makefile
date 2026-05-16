# Makefile for Drone Mapper Simulation
#
# Requires C++20 and the following libraries (managed via vcpkg):
#   mp-units   — dimensional analysis / strong unit types
#   tinynpy    — loading .npy voxel grid maps
#   GTest      — unit testing (also available via apt: libgtest-dev)
#
# Quick dependency setup:
#   sudo apt-get install g++-12 libgtest-dev
#   git clone https://github.com/microsoft/vcpkg ~/vcpkg && ~/vcpkg/bootstrap-vcpkg.sh
#   ~/vcpkg/vcpkg install mp-units tinynpy
#   make build VCPKG_ROOT=~/vcpkg

# ---------------------------------------------------------------------------
# Compiler — mp-units v2 requires GCC 12+ for full C++20 support
# Override on the command line: make CXX=g++-13
# ---------------------------------------------------------------------------
CXX      = g++-12
CXXFLAGS = -std=c++20 -Wall -Wextra -O2

# ---------------------------------------------------------------------------
# vcpkg integration
# Override VCPKG_ROOT on the command line if vcpkg lives elsewhere:
#   make build VCPKG_ROOT=~/vcpkg
# ---------------------------------------------------------------------------
VCPKG_ROOT    ?= /usr/local/vcpkg
VCPKG_TRIPLET ?= x64-linux
VCPKG_INC      = $(VCPKG_ROOT)/installed/$(VCPKG_TRIPLET)/include
VCPKG_LIB      = $(VCPKG_ROOT)/installed/$(VCPKG_TRIPLET)/lib

CXXFLAGS += -I$(VCPKG_INC)
LDFLAGS   = -L$(VCPKG_LIB) -lm

# ---------------------------------------------------------------------------
# Sources
# ---------------------------------------------------------------------------
SRCDIR   = src
BUILDDIR = build
TARGET   = $(BUILDDIR)/drone_mapper

SOURCES = $(wildcard $(SRCDIR)/*.cpp)
OBJECTS = $(SOURCES:$(SRCDIR)/%.cpp=$(BUILDDIR)/%.o)
HEADERS = $(wildcard $(SRCDIR)/*.h)

# ---------------------------------------------------------------------------
# Phony targets
# ---------------------------------------------------------------------------
.PHONY: all build run test check-deps clean help

all: build

# ---------------------------------------------------------------------------
# Main build
# ---------------------------------------------------------------------------
build: $(TARGET)

$(TARGET): $(OBJECTS)
	@mkdir -p $(BUILDDIR)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)
	@echo "Build complete: $@"

$(BUILDDIR)/%.o: $(SRCDIR)/%.cpp $(HEADERS)
	@mkdir -p $(BUILDDIR)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

# ---------------------------------------------------------------------------
# GTest suite
# Exclude main.o so the test binary has its own entry point.
# ---------------------------------------------------------------------------
TEST_SRCDIR = tests
TEST_SOURCES = $(wildcard $(TEST_SRCDIR)/*.cpp)
TEST_OBJECTS = $(filter-out $(BUILDDIR)/main.o, $(OBJECTS))
TEST_TARGET  = $(BUILDDIR)/run_tests
GTEST_FLAGS  = -lgtest -lgtest_main -pthread

test: $(TEST_TARGET)
	$(TEST_TARGET)

$(TEST_TARGET): $(TEST_OBJECTS) $(TEST_SOURCES)
	@mkdir -p $(BUILDDIR)
	$(CXX) $(CXXFLAGS) -I$(SRCDIR) -o $@ $^ $(LDFLAGS) $(GTEST_FLAGS)

# ---------------------------------------------------------------------------
# Run simulation
# ---------------------------------------------------------------------------
run: build
	@if [ -d "test_data" ]; then \
		$(TARGET) test_data; \
	else \
		echo "Error: test_data directory not found"; \
		exit 1; \
	fi

# ---------------------------------------------------------------------------
# Dependency checker
# ---------------------------------------------------------------------------
check-deps:
	@echo "Checking build dependencies..."
	@if which $(CXX) >/dev/null 2>&1; then \
		echo "  [OK]      $(CXX) ($$($(CXX) --version | head -1))"; \
	else \
		echo "  [MISSING] $(CXX) — sudo apt-get install g++-12"; \
	fi
	@if [ -d "$(VCPKG_ROOT)" ]; then \
		echo "  [OK]      vcpkg at $(VCPKG_ROOT)"; \
	else \
		echo "  [MISSING] vcpkg — git clone https://github.com/microsoft/vcpkg $(VCPKG_ROOT) && $(VCPKG_ROOT)/bootstrap-vcpkg.sh"; \
	fi
	@if [ -f "$(VCPKG_INC)/mp-units/framework.h" ]; then \
		echo "  [OK]      mp-units"; \
	else \
		echo "  [MISSING] mp-units — $(VCPKG_ROOT)/vcpkg install mp-units"; \
	fi
	@if [ -f "$(VCPKG_INC)/TinyNPY.h" ]; then \
		echo "  [OK]      tinynpy"; \
	else \
		echo "  [MISSING] tinynpy — $(VCPKG_ROOT)/vcpkg install tinynpy"; \
	fi
	@if [ -f "/usr/include/gtest/gtest.h" ] || [ -f "$(VCPKG_INC)/gtest/gtest.h" ]; then \
		echo "  [OK]      gtest"; \
	else \
		echo "  [MISSING] gtest — sudo apt-get install libgtest-dev"; \
	fi
	@echo ""
	@echo "To override the vcpkg location: make build VCPKG_ROOT=<path>"

# ---------------------------------------------------------------------------
# Clean
# ---------------------------------------------------------------------------
clean:
	@rm -rf $(BUILDDIR)
	@echo "Clean complete"

# ---------------------------------------------------------------------------
# Help
# ---------------------------------------------------------------------------
help:
	@echo "Drone Mapper Simulation — Makefile targets:"
	@echo "  make build        - Compile the main executable (C++20)"
	@echo "  make test         - Build and run the GTest suite"
	@echo "  make run          - Run simulation with test data"
	@echo "  make check-deps   - Verify all build dependencies are present"
	@echo "  make clean        - Remove build artifacts"
	@echo ""
	@echo "Required toolchain (matches teacher reference repo):"
	@echo "  Compiler:  g++-12 or newer   (C++20, required by mp-units v2)"
	@echo "  Standard:  -std=c++20"
	@echo "  Libraries: mp-units, tinynpy (via vcpkg), gtest (via apt or vcpkg)"
	@echo ""
	@echo "Quick setup:"
	@echo "  sudo apt-get install g++-12 libgtest-dev"
	@echo "  git clone https://github.com/microsoft/vcpkg ~/vcpkg"
	@echo "  ~/vcpkg/bootstrap-vcpkg.sh"
	@echo "  ~/vcpkg/vcpkg install mp-units tinynpy"
	@echo "  make build VCPKG_ROOT=~/vcpkg"
	@echo ""
	@echo "Override VCPKG_ROOT if not at /usr/local/vcpkg:"
	@echo "  make build VCPKG_ROOT=~/vcpkg"
