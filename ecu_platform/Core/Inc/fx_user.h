/*
 * FileX build options for the ECU (picked up through FX_INCLUDE_USER_DEFINE_FILE; library and application
 * must both see this file). Everything not listed keeps the FileX default.
 *
 * Not set, on purpose:
 *   FX_STANDALONE_ENABLE   - FileX runs on ThreadX with its internal mutex protection (multiple threads may use it).
 *   FX_SINGLE_THREAD       - same reason.
 *   FX_ENABLE_EXFAT        - this FileX source tree (v6.4.5) contains no exFAT code, so the macro does not exist;
 *                            exFAT cards fail to mount (see fx_sd_driver.c).
 */
#ifndef FX_USER_H
#define FX_USER_H

#endif /* FX_USER_H */
