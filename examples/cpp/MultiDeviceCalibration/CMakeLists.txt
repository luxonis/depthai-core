project(multi_device_calibration_examples)
cmake_minimum_required(VERSION 3.10)

# Registered without test labels: these examples need at least two devices
dai_add_example(multi_device_calibration multi_device_calibration.cpp OFF OFF)
dai_add_example(multi_device_calibration_constraints multi_device_calibration_constraints.cpp OFF OFF)
