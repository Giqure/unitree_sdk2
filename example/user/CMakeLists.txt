add_executable(rule_app
    rule_app.cpp
    parse.cpp)
target_link_libraries(rule_app unitree_sdk2)

add_subdirectory(vln-governer)
