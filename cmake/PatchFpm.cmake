# fpm assumes its intermediate type is a built-in integer. MSVC has no 128-bit built-in, only the
# std::_Signed128 class, so the patched copy checks signedness through std::numeric_limits and
# converts to and from floating point through the 64-bit base type. Multiplication rounds with a
# shift instead of a 128-bit division, so exact ties round up instead of away from zero. The
# floating point constructor is deleted so a float can never enter the simulation.
set(FPM_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/fpm/include/fpm")
set(FPM_PATCHED "${CMAKE_CURRENT_BINARY_DIR}/fpm/include")

file(READ "${FPM_SOURCE}/fixed.hpp" FPM_FIXED)

function(patch_fpm search replacement)
    string(FIND "${FPM_FIXED}" "${search}" found_at)
    if(found_at EQUAL -1)
        message(FATAL_ERROR "fpm changed: '${search}' is gone from fixed.hpp")
    endif()
    string(REPLACE "${search}" "${replacement}" patched "${FPM_FIXED}")
    set(FPM_FIXED "${patched}" PARENT_SCOPE)
endfunction()

patch_fpm("constexpr inline explicit fixed(T val) noexcept
        : m_value(static_cast<BaseType>((EnableRounding) ?
\t\t       (val >= 0.0) ? (val * FRACTION_MULT + T{0.5}) : (val * FRACTION_MULT - T{0.5})
\t\t      : (val * FRACTION_MULT)))
    {}"
    "explicit fixed(T val) = delete;")

patch_fpm("std::is_signed<IntermediateType>::value == std::is_signed<BaseType>::value"
    "std::numeric_limits<IntermediateType>::is_signed == std::numeric_limits<BaseType>::is_signed")
patch_fpm("val * FRACTION_MULT" "val * (BaseType(1) << FractionBits)")
patch_fpm("static_cast<T>(m_value) / FRACTION_MULT"
    "static_cast<T>(m_value) / static_cast<T>(BaseType(1) << FractionBits)")

patch_fpm("auto value = (static_cast<IntermediateType>(m_value) * y.m_value) / (FRACTION_MULT / 2);"
    "auto value = ((static_cast<IntermediateType>(m_value) * y.m_value + FRACTION_MULT / 2) >> FractionBits) * 2;")

file(MAKE_DIRECTORY "${FPM_PATCHED}/fpm")
file(WRITE "${FPM_PATCHED}/fpm/fixed.hpp" "${FPM_FIXED}")
configure_file("${FPM_SOURCE}/math.hpp" "${FPM_PATCHED}/fpm/math.hpp" COPYONLY)
configure_file("${FPM_SOURCE}/ios.hpp" "${FPM_PATCHED}/fpm/ios.hpp" COPYONLY)
