/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * frag_nr_dci_size_nrb.inc: Extract of OAI's nr_dci_size (bandwidth).
 */
  uint16_t N_RB = cset0_bwp_size;
  if (DL_BWP)
    N_RB = get_rb_bwp_dci(format,
                          ss_type,
                          cset0_bwp_size,
                          UL_BWP->BWPSize,
                          DL_BWP->BWPSize,
                          sc_info->initial_ul_BWPSize,
                          sc_info->initial_dl_BWPSize);
