/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Which imported dma-bufs the GPU maps cached-coherent: the pure part, kept free of kernel
 * headers so a host test can compile it (the includer supplies strcmp and bool).
 *
 * A udmabuf is ordinary user memory that the CPU keeps writing and reading through its cache
 * while the GPU uses it (an emulator's guest memory). Mapped write-combined, the GPU neither
 * sees the CPU's dirty lines nor invalidates them when it writes, so a value the CPU reads back
 * and resets every frame comes back stale now and then. Where the GPU is IO-coherent, such a
 * buffer is mapped cached-coherent so the GPU snoops the CPU caches. Every other exporter's
 * buffers keep write-combined, as before.
 */
#ifndef MSM_GEM_IMPORT_COHERENT_H
#define MSM_GEM_IMPORT_COHERENT_H

static inline bool msm_gem_import_coherent(bool has_cached_coherent, const char *exp_name)
{
	return has_cached_coherent && exp_name && !strcmp(exp_name, "udmabuf");
}

#endif
