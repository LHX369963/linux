/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
/*
 * Phytium PE2204 pinctrl pinmux encoding macros
 *
 * Copyright (c) 2023-2024 Phytium Technology Co., Ltd.
 */

#ifndef _DT_BINDINGS_PINCTRL_PHYTIUM_PE2204_H
#define _DT_BINDINGS_PINCTRL_PHYTIUM_PE2204_H

#define PE2204_PINMUX(pin, func)	(((pin) << 8) | (func))

#endif /* _DT_BINDINGS_PINCTRL_PHYTIUM_PE2204_H */
