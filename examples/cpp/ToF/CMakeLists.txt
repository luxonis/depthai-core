project(tof_examples)
cmake_minimum_required(VERSION 3.10)

## function: dai_add_example(example_name example_src enable_test use_pcl)
## function: dai_set_example_test_labels(example_name ...)

dai_add_example(tof_minimal tof_minimal.cpp OFF OFF)
dai_add_example(tof_all_queues tof_all_queues.cpp OFF OFF)
dai_add_example(tof_align tof_align.cpp OFF OFF)
dai_add_example(tof_modulation_frequencies tof_modulation_frequencies.cpp OFF OFF)
dai_add_example(tof_modulation_presets tof_modulation_presets.cpp OFF OFF)
