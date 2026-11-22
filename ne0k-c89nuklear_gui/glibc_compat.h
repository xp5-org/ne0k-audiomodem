/* glibc_compat.h -- force-included (-include) on Linux x86_64 by build.sh.
 * Keeps the binary runnable on older glibc (Ubuntu 22.04 = 2.35, the m6600 release laptop):
 * a build host with glibc >= 2.38 otherwise binds fmod to the new fmod@GLIBC_2.38 symbol and the
 * loader refuses to start ("version `GLIBC_2.38' not found").  The old symbol is the same function. */
#if defined(__linux__) && defined(__x86_64__)   /* __GLIBC__ is not defined yet: nothing is included */
__asm__(".symver fmod,fmod@GLIBC_2.2.5");
#endif
