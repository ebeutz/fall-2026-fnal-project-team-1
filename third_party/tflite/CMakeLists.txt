# The CMake project scripts/build-tflite.sh builds: TensorFlow's own tensorflow/lite project
# plus our libtensorflowlite_c.so. It replaces tensorflow/lite/c/CMakeLists.txt because that
# one (1) only exports the C API objects c_api.cc happens to pull in, so the delegate entry
# points the app looks up with dlsym were missing, and (2) on Android builds the GPU delegate
# with OpenCL only (-DCL_DELEGATE_NO_GL); here the OpenGL ES backend is added back, so phones
# without a usable OpenCL driver (Pixels, for one) still run on the GPU.
cmake_minimum_required(VERSION 3.16)
project(robocar-tflite C CXX)

set(TENSORFLOW_SOURCE_DIR "" CACHE PATH "TensorFlow checkout")
if(NOT EXISTS "${TENSORFLOW_SOURCE_DIR}/tensorflow/lite/CMakeLists.txt")
  message(FATAL_ERROR "set TENSORFLOW_SOURCE_DIR to a TensorFlow checkout")
endif()
set(TFLITE_SOURCE_DIR "${TENSORFLOW_SOURCE_DIR}/tensorflow/lite")

add_subdirectory("${TFLITE_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/tensorflow-lite"
  EXCLUDE_FROM_ALL)
set(CMAKE_CXX_STANDARD 20)

# The C entry points that must be exported. The C library is linked against the static
# tensorflow-lite archive, which only contributes the objects something refers to, so each
# delegate's entry points are named on the link line to pull their objects in.
set(KEEP_SYMBOLS
  TfLiteXNNPackDelegateCreate
  TfLiteXNNPackDelegateDelete
  TfLiteXNNPackDelegateOptionsDefault
)

if(ANDROID)
  list(APPEND KEEP_SYMBOLS
    # The NNAPI delegate (Android's route to vendor NPUs, Pixel Tensor TPU included).
    TfLiteNnapiDelegateOptionsDefault
    TfLiteNnapiDelegateCreate
    TfLiteNnapiDelegateDelete
  )
endif()

if(ANDROID AND TFLITE_ENABLE_GPU)
  list(APPEND KEEP_SYMBOLS
    TfLiteGpuDelegateOptionsV2Default
    TfLiteGpuDelegateV2Create
    TfLiteGpuDelegateV2Delete
  )

  # OpenGL ES backend: TensorFlow's CMake leaves out delegates/gpu/gl and the CL<->GL
  # interop files, and compiles everything with CL_DELEGATE_NO_GL.
  foreach(prop COMPILE_OPTIONS INTERFACE_COMPILE_OPTIONS)
    get_target_property(opts tensorflow-lite ${prop})
    if(opts)
      list(REMOVE_ITEM opts "-DCL_DELEGATE_NO_GL")
      set_target_properties(tensorflow-lite PROPERTIES ${prop} "${opts}")
    endif()
  endforeach()

  set(GPU_DIR "${TFLITE_SOURCE_DIR}/delegates/gpu")
  file(GLOB GL_SRCS
    "${GPU_DIR}/gl/*.cc"
    "${GPU_DIR}/gl/compiler/*.cc"
    "${GPU_DIR}/gl/converters/*.cc"
    "${GPU_DIR}/gl/kernels/*.cc"
    "${GPU_DIR}/gl/workgroups/*.cc"
  )
  list(FILTER GL_SRCS EXCLUDE REGEX "(_test|test_util|_test_util)\\.cc$")
  list(APPEND GL_SRCS
    "${GPU_DIR}/cl/gl_interop.cc"
    "${GPU_DIR}/cl/egl_sync.cc"
  )

  # The GL backend's flatbuffers schemas (FLATC_BIN is the host flatc TensorFlow's CMake
  # finds in TFLITE_HOST_TOOLS_DIR when cross compiling), compiled with the flags TensorFlow's Bazel build
  # uses (flatbuffer_cc_library's defaults, --scoped-enums alone for compiled_model).
  set(GL_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/gen")
  set(GL_GEN_OUT "${GL_GEN_DIR}/tensorflow/lite/delegates/gpu/gl")
  set(GL_GEN_HDRS)
  foreach(schema common metadata workgroups compiled_model)
    if(schema STREQUAL "compiled_model")
      set(args --scoped-enums)
    else()
      set(args --gen-object-api --gen-compare --no-includes --reflect-names --force-empty)
    endif()
    add_custom_command(
      OUTPUT "${GL_GEN_OUT}/${schema}_generated.h"
      COMMAND "${CMAKE_COMMAND}" -E make_directory "${GL_GEN_OUT}"
      COMMAND "${FLATC_BIN}" --cpp ${args}
        -I "${GPU_DIR}/gl" -o "${GL_GEN_OUT}" "${GPU_DIR}/gl/${schema}.fbs"
      DEPENDS "${GPU_DIR}/gl/${schema}.fbs"
      VERBATIM
    )
    list(APPEND GL_GEN_HDRS "${GL_GEN_OUT}/${schema}_generated.h")
  endforeach()
  add_custom_target(tflite_gl_fbs DEPENDS ${GL_GEN_HDRS})
  add_dependencies(tensorflow-lite tflite_gl_fbs)

  target_sources(tensorflow-lite PRIVATE ${GL_SRCS})
  target_include_directories(tensorflow-lite PRIVATE "${GL_GEN_DIR}")
  target_link_libraries(tensorflow-lite PUBLIC EGL GLESv3 android)
endif()

add_library(tensorflowlite_c SHARED
  "${TFLITE_SOURCE_DIR}/core/c/c_api.cc"
  "${TFLITE_SOURCE_DIR}/core/c/c_api_experimental.cc"
  "${TFLITE_SOURCE_DIR}/core/c/common.cc"
  "${TFLITE_SOURCE_DIR}/core/c/operator.cc"
)
target_link_libraries(tensorflowlite_c PRIVATE tensorflow-lite)
# Export TfLite* (the C API and the delegates' C entry points) and hide everything else.
target_link_options(tensorflowlite_c PRIVATE
  "-Wl,--version-script,${TFLITE_SOURCE_DIR}/c/version_script.lds")
foreach(sym ${KEEP_SYMBOLS})
  target_link_options(tensorflowlite_c PRIVATE "-Wl,--undefined=${sym}")
endforeach()
