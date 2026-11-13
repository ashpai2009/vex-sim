#pragma once
// PROS links every file under a project's static/ folder into the program as
// _binary_static_<name>_start/_size symbols (firmware/hot-cold-asset.mk), and
// libraries such as LemLib declare them through an ASSET(name) macro that takes the
// *address* of _size as the length. That relies on a GNU ld absolute symbol, which
// macOS's linker relocates like any other address. tools/build-pros-program.py
// therefore links each static file with _start and _end symbols and force-includes
// this header, which defines the same packed `asset` record and ASSET/ASSET_LIB
// macros computing the length as end - start. The guard is the one the PROS-style
// asset.hpp uses, so the project's own copy then adds nothing. Team files are not
// changed; only the build of the simulator's mirror sees this header.
#include <stddef.h>
#include <stdint.h>
#ifndef _ASSET_H_
#define _ASSET_H_
#ifdef __cplusplus
extern "C" {
#endif
typedef struct __attribute__((__packed__)) _asset {
  uint8_t* buf;
  size_t size;
} asset;
#ifdef __cplusplus
}
#define VEXSIM_ASSET_EXTERN extern "C"
#else
#define VEXSIM_ASSET_EXTERN extern
#endif
#define ASSET(x)                                                                          \
  VEXSIM_ASSET_EXTERN uint8_t _binary_static_##x##_start[], _binary_static_##x##_end[];   \
  static asset x = {_binary_static_##x##_start, (size_t)(_binary_static_##x##_end - _binary_static_##x##_start)};
#define ASSET_LIB(x)                                                                                  \
  VEXSIM_ASSET_EXTERN uint8_t _binary_static_lib_##x##_start[], _binary_static_lib_##x##_end[];       \
  static asset x = {_binary_static_lib_##x##_start, (size_t)(_binary_static_lib_##x##_end - _binary_static_lib_##x##_start)};
#endif
