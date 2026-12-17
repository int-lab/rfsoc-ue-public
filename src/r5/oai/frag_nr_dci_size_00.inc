/* SPDX-License-Identifier: LicenseRef-CSSL-1.0
 * Derived from OpenAirInterface v3.0.0; modified for RFSoC UE.
 * frag_nr_dci_size_00.inc: Extract of OAI's nr_dci_size (DCI format 0_0).
 */
    case NR_UL_DCI_FORMAT_0_0:
      /// fixed: Format identifier 1, Hop flag 1, MCS 5, NDI 1, RV 2, HARQ PID 4, PUSCH TPC 2 Time Domain assgnmt 4 --20
      size += 20;
      // HARQ pid - 4bits , Spec 38.212 section 7.3.1.1.1
      dci_pdu->harq_pid.nbits = 4;
      // Freq domain assignment -- hopping scenario to be updated
      dci_pdu->frequency_domain_assignment.nbits = ceil_log2_u32((N_RB * (N_RB + 1)) >> 1);
      size += dci_pdu->frequency_domain_assignment.nbits;
      if (alt_size) {
        if(alt_size >= size)
          size += alt_size - size; // Padding to match 1_0 size
        else if (ss_type == NR_SearchSpace__searchSpaceType_PR_common) {
          dci_pdu->frequency_domain_assignment.nbits -= (size - alt_size);
          size = alt_size;
        }
      }
      // UL/SUL indicator assumed to be 0
      break;
