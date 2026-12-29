# CrossDC 平台模块:统一算法接口 + 注册表 + 事件分发 + 网侧机制(探测/速率控制)
build_lib(
  LIBNAME crossdc
  SOURCE_FILES
    helper/crossdc-helper.cc
    model/crossdc-algo.cc
    model/crossdc-platform.cc
    model/epfc.cc
    model/probe-header.cc
  HEADER_FILES
    helper/crossdc-helper.h
    model/crossdc-algo.h
    model/crossdc-platform.h
    model/epfc.h
    model/probe-header.h
  LIBRARIES_TO_LINK ${libcore}
                    ${libnetwork}
                    ${libpoint-to-point}
)
