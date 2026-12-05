# The CMake project scripts/build-tflite.sh builds for linux-x86_64: TensorFlow's own
# tensorflow/lite project plus our libtensorflowlite_c.so. It stands in for
# tensorflow/lite/c/CMakeLists.txt, which links the C library against the static
# tensorflow-lite archive and so only exports the C functions c_api.cc happens to pull in;
# here c_api_opaque.h's functions and the XNNPACK delegate's entry points, which the app
# looks up with dlsym, are pulled in explicitly. (Android uses Google's prebuilt library,
# which exports both; see scripts/build-tflite.sh.)
cmake_minimum_required(VERSION 3.16)
project(robocar-tflite C CXX)

set(TENSORFLOW_SOURCE_DIR "" CACHE PATH "TensorFlow checkout")
if(NOT EXISTS "${TENSORFLOW_SOURCE_DIR}/tensorflow/lite/CMakeLists.txt")
  message(FATAL_ERROR "set TENSORFLOW_SOURCE_DIR to a TensorFlow checkout")
endif()
set(TFLITE_SOURCE_DIR "${TENSORFLOW_SOURCE_DIR}/tensorflow/lite")
set(TF_RELEASE "" CACHE STRING "The TensorFlow release being built, e.g. 2.22.0")

add_subdirectory("${TFLITE_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/tensorflow-lite"
  EXCLUDE_FROM_ALL)
set(CMAKE_CXX_STANDARD 20)

add_library(tensorflowlite_c SHARED
  "${TFLITE_SOURCE_DIR}/core/c/c_api.cc"
  "${TFLITE_SOURCE_DIR}/core/c/c_api_experimental.cc"
  "${TFLITE_SOURCE_DIR}/core/c/c_api_opaque.cc"
  "${TFLITE_SOURCE_DIR}/core/c/common.cc"
  "${TFLITE_SOURCE_DIR}/core/c/operator.cc"
)
target_link_libraries(tensorflowlite_c PRIVATE tensorflow-lite)
# tensorflow/lite/version.h still says 2.19.0; make TfLiteVersion() tell the truth.
if(TF_RELEASE MATCHES "^([0-9]+)\\.([0-9]+)\\.([0-9]+)$")
  target_compile_definitions(tensorflowlite_c PRIVATE
    TF_MAJOR_VERSION=${CMAKE_MATCH_1}
    TF_MINOR_VERSION=${CMAKE_MATCH_2}
    TF_PATCH_VERSION=${CMAKE_MATCH_3})
endif()
# Export TfLite* (the C API and the delegates' C entry points) and hide everything else.
target_link_options(tensorflowlite_c PRIVATE
  "-Wl,--version-script,${TFLITE_SOURCE_DIR}/c/version_script.lds")
# Naming a symbol as undefined makes the linker take its object out of the archive.
foreach(sym
    TfLiteXNNPackDelegateCreate
    TfLiteXNNPackDelegateDelete
    TfLiteXNNPackDelegateOptionsDefault)
  target_link_options(tensorflowlite_c PRIVATE "-Wl,--undefined=${sym}")
endforeach()
