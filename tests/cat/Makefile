# Host unit tests for the CAT setting value encodings and the CI-V address rule. See ../common/host_tests.mk.

NAME := cat_tests
# Pure firmware sources under test. They must not include Arduino.h.
FIRMWARE_SRCS := cat_setting_codec.cpp kenwood_codec.cpp rx_filter_codec.cpp radio_band_codec.cpp \
                 elecraft_codec.cpp yaesu_menu_codec.cpp

include ../common/host_tests.mk
