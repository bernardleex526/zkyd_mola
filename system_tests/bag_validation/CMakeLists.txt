cmake_minimum_required(VERSION 3.16)
project(zkyd_mola_bag_validation LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  ${PROJECT_NAME}/validator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME validator
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_report_rules test/test_report_rules.py
    TIMEOUT 60
    ENV "PYTHONDONTWRITEBYTECODE=1"
  )
  ament_add_pytest_test(test_validator test/test_validator.py
    TIMEOUT 60
    ENV "PYTHONDONTWRITEBYTECODE=1"
  )
  ament_add_pytest_test(test_launch_contract test/test_launch_contract.py
    TIMEOUT 60
    ENV "PYTHONDONTWRITEBYTECODE=1"
  )
endif()

ament_package()
