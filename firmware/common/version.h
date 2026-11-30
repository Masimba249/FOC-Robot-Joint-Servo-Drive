/**
 * @file version.h
 * @brief Firmware version. CMake passes the values from the git tag
 *        (vMAJOR.MINOR.PATCH) with -D; these are the fall-backs.
 */
#ifndef VERSION_H
#define VERSION_H

#ifndef FW_VERSION_MAJOR
#define FW_VERSION_MAJOR 0
#endif
#ifndef FW_VERSION_MINOR
#define FW_VERSION_MINOR 1
#endif
#ifndef FW_VERSION_PATCH
#define FW_VERSION_PATCH 0
#endif
#ifndef FW_GIT_HASH
#define FW_GIT_HASH "unknown"
#endif

#define FW_STR_(x) #x
#define FW_STR(x) FW_STR_(x)
#define FW_VERSION_STRING \
    FW_STR(FW_VERSION_MAJOR) "." FW_STR(FW_VERSION_MINOR) "." FW_STR(FW_VERSION_PATCH)

#define HW_VERSION_STRING "rev A"
#define DEVICE_NAME       "FOC Servo Drive"

#define CO_VENDOR_ID      0x00000000UL   /* assign your CiA vendor ID here */
#define CO_PRODUCT_CODE   0x00000402UL
#define CO_DEVICE_TYPE    0x00020192UL   /* CiA 402, servo drive */

#endif /* VERSION_H */
