project(system_logger_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(system_logger system_logger.cpp ON OFF)
dai_set_example_test_labels(system_logger ondevice rvc2_all rvc4 ci_weekly)