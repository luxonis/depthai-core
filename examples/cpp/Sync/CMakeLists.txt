project(sync_examples)
cmake_minimum_required(VERSION 3.10)

dai_add_example(sync sync.cpp ON OFF)
dai_set_example_test_labels(sync ondevice rvc2_all rvc4 ci_weekly)

dai_add_example(sync_runtime_config sync_runtime_config.cpp ON OFF)
dai_set_example_test_labels(sync_runtime_config ondevice rvc2_all rvc4 ci_weekly)
