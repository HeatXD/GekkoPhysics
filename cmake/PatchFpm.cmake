# fpm checks signedness with std::is_signed, which is false for MSVC's 128-bit integer class.
# std::numeric_limits works for it, so the patched copy lets fixed<int64_t, int128, 16> build everywhere.
set(FPM_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/fpm/include/fpm")
set(FPM_PATCHED "${CMAKE_CURRENT_BINARY_DIR}/fpm/include")

file(READ "${FPM_SOURCE}/fixed.hpp" FPM_FIXED)
set(FPM_SIGNED_CHECK "std::is_signed<IntermediateType>::value == std::is_signed<BaseType>::value")
string(FIND "${FPM_FIXED}" "${FPM_SIGNED_CHECK}" FPM_SIGNED_CHECK_AT)
if(FPM_SIGNED_CHECK_AT EQUAL -1)
    message(FATAL_ERROR "fpm changed: the signedness check to patch in fixed.hpp is gone")
endif()
string(REPLACE "${FPM_SIGNED_CHECK}"
    "std::numeric_limits<IntermediateType>::is_signed == std::numeric_limits<BaseType>::is_signed"
    FPM_FIXED "${FPM_FIXED}")

file(MAKE_DIRECTORY "${FPM_PATCHED}/fpm")
file(WRITE "${FPM_PATCHED}/fpm/fixed.hpp" "${FPM_FIXED}")
configure_file("${FPM_SOURCE}/math.hpp" "${FPM_PATCHED}/fpm/math.hpp" COPYONLY)
configure_file("${FPM_SOURCE}/ios.hpp" "${FPM_PATCHED}/fpm/ios.hpp" COPYONLY)
