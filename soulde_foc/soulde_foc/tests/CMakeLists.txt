add_executable(foc_tests test_foc.c)
target_link_libraries(foc_tests PRIVATE soulde::foc)
add_test(NAME foc_tests COMMAND foc_tests)
