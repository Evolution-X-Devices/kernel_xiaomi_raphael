#ifndef __KSU_H_APK_V2_SIGN
#define __KSU_H_APK_V2_SIGN

#include <linux/types.h>

// Ranks of a manager APK by its signing certificate, best first
#define KSU_MANAGER_RANK_NONE 0
#define KSU_MANAGER_RANK_FORK 1 // another KernelSU fork, CONFIG_KSU_MULTI_MANAGER
#define KSU_MANAGER_RANK_NEXT 2 // KernelSU-Next

int ksu_manager_apk_rank(char *path);
bool is_manager_apk(char *path);
int get_pkg_from_apk_dir_path(char *pkg, const char *path);

#endif
