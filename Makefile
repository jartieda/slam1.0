BUILD_DIR=build

OBJECT_NAMES=datacam.o \
estimator.o \
map.o \
particlefilter.o \
tracker_surf.o \
tracker_harris.o \
xmlParser.o \
dataout.o \
freecam.o \
modelcam.o \
surf.o \
updater.o \
elempunto.o \
kalman.o \
model.o \
trackerfile.o \
tracker.o

OBJS=$(addprefix $(BUILD_DIR)/,$(OBJECT_NAMES))

CXXFLAGS += $(shell pkg-config --cflags opencv4) -g -MMD -MP
LDLIBS += $(shell pkg-config --libs opencv4) -lgsl -lgslcblas

all: slam

$(BUILD_DIR):
	mkdir -p $@

$(BUILD_DIR)/%.o: ./src/%.cpp | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

slam: $(OBJS) $(BUILD_DIR)/test2.o
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD_DIR)/test2.o: ./test1/test2.cpp | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

$(BUILD_DIR)/opencv4_test.o: ./test1/opencv4_test.cpp | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@

opencv4_test: $(OBJS) $(BUILD_DIR)/opencv4_test.o
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

check: opencv4_test
	./opencv4_test

clean:
	rm -f $(OBJS) $(BUILD_DIR)/test2.o $(BUILD_DIR)/opencv4_test.o $(OBJS:.o=.d) $(BUILD_DIR)/test2.d $(BUILD_DIR)/opencv4_test.d slam opencv4_test
	@if [ -d $(BUILD_DIR) ]; then rmdir --ignore-fail-on-non-empty $(BUILD_DIR); fi

.PHONY: all check clean
-include $(OBJS:.o=.d) $(BUILD_DIR)/test2.d $(BUILD_DIR)/opencv4_test.d

