/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_API_AMR_MANAGER_C_HPP_
#define AMR_API_AMR_MANAGER_C_HPP_

/**
   * @desc Initialize AMR, AMR controler starts working,
   * application can call to other interfaces
   * @return true or false
   */
  gboolean init_amr();

  /**
   * @desc Release AMR, AMR controler stops working,
   * application calls to other interfaces will fail
   * @return true or false
   */
  gboolean release_amr();

#endif  // AMR_API_AMR_MANAGER_C_HPP_
