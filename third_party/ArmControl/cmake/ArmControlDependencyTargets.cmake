# 保留可重定位的依赖目标，由使用方的 CMake 解析安装路径。
if(NOT TARGET arm_ctrl::rbdl)
    add_library(arm_ctrl::rbdl UNKNOWN IMPORTED)
    set_target_properties(arm_ctrl::rbdl PROPERTIES
        IMPORTED_LOCATION "${RBDL_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${RBDL_INCLUDE_DIR}"
    )
endif()

if(NOT TARGET arm_ctrl::daqp)
    add_library(arm_ctrl::daqp INTERFACE IMPORTED)
    if(TARGET daqp::daqpstat)
        target_link_libraries(arm_ctrl::daqp INTERFACE daqp::daqpstat)
    else()
        target_link_libraries(arm_ctrl::daqp INTERFACE daqpstat)
    endif()
endif()
