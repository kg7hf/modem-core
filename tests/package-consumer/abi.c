// Copyright (C) 2026 Paul R. Decker (KG7HF)

/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <modem/api/module_api.h>
_Static_assert(M110_MODULE_ABI_MAJOR == 0, "Draft ABI family");
int public_abi_version(void)
{
    return M110_MODULE_ABI_MINOR;
}
