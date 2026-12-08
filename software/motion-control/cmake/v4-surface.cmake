# Host-only angle sweep. The firmware takes all calibration values from its header.
set(MOTIONSCRIBE_CONTACT_TILT_DEG "" CACHE STRING "Candidate contact tilt in degrees")
set(v4_surface_definitions)
if(NOT "${MOTIONSCRIBE_CONTACT_TILT_DEG}" STREQUAL "")
    if(NOT "${MOTIONSCRIBE_CONTACT_TILT_DEG}" MATCHES "^[0-9]+([.][0-9]+)?$")
        message(FATAL_ERROR "MOTIONSCRIBE_CONTACT_TILT_DEG must be a decimal number")
    endif()
    list(APPEND v4_surface_definitions "MOTIONSCRIBE_CONTACT_TILT_DEG=${MOTIONSCRIBE_CONTACT_TILT_DEG}")
endif()
