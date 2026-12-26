// SPDX-License-Identifier: MIT OR Apache-2.0
// Stands in for the C library header in the browser build, which has none.
#pragma once
#define __GLIBC_PREREQ(major, minor) 0
#define __BEGIN_DECLS extern "C" {
#define __END_DECLS }
#define __THROW
