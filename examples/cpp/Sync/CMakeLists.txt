project(sync_examples)
cmake_minimum_required(VERSION 3.10)

## function: dai_add_example(example_name example_src enable_test use_pcl)
## function: dai_set_example_test_labels(example_name ...)

dai_add_example(sync sync.cpp ON OFF)
dai_set_example_test_labels(sync ondevice rvc2_all rvc4 ci)

dai_add_example(sync_runtime_config sync_runtime_config.cpp ON OFF)
dai_set_example_test_labels(sync_runtime_config ondevice rvc2_all rvc4 ci)
