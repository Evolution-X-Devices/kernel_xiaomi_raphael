#ifndef __KSU_H_MANAGER_SIGN
#define __KSU_H_MANAGER_SIGN

/*
 * Signing certificates of the other KernelSU managers this kernel accepts with
 * CONFIG_KSU_MULTI_MANAGER, as their own kernels expect them. KernelSU-Next's
 * own one is EXPECTED_MANAGER_SIZE/HASH from Kbuild.
 */

// tiann/KernelSU
#define EXPECTED_SIZE_OFFICIAL 0x33b
#define EXPECTED_HASH_OFFICIAL "c371061b19d8c7d7d6133c6a9bafe198fa944e50c1b31c9d8daa8d7f1fc2d2d6"

// Baka-SU/BakaSU, formerly ReSukiSU
#define EXPECTED_SIZE_BAKASU 0x377
#define EXPECTED_HASH_BAKASU "d3469712b6214462764a1d8d3e5cbe1d6819a0b629791b9f4101867821f1df64"

// SukiSU-Nova/SukiSU-Nova, formerly SukiSU-Ultra, which signs with the same key
#define EXPECTED_SIZE_SUKISU 0x35c
#define EXPECTED_HASH_SUKISU "947ae944f3de4ed4c21a7e4f7953ecf351bfa2b36239da37a34111ad29993eef"

#endif /* __KSU_H_MANAGER_SIGN */
