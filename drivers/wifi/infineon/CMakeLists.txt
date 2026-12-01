# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

add_subdirectory_ifdef(CONFIG_WIFI_AIROC_NATIVE native)
add_subdirectory_ifdef(CONFIG_WIFI_AIROC_WHD whd)
