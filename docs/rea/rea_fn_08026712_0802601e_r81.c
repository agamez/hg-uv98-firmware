/* REA session 81 fresh decompiles (the goal c4759a83 p1 REA pass after
 * the 2-run budget end). Source artifact:
 *   firmware/MAIN-MCU-HG-UV98-V1.0.1-190416.bin
 *   sha256 733616010b6d647fe806ae79eaf78b90727344819806c05c1d6e83e71e7b66b2
 * Provider: Ghidra 12.1.4 raw-binary arm (binary loader, entry 0x08004000).
 * Evidence: ev_9994fa61cb26b84118c55d1aa7edc5b609c5354d1907dd1cab5b4e72e0a1b138
 * NOTE: addresses are flash space; file offset = address - 0x08004000.
 */

/* ===== FUN_08026712 (file 0x22712) =====
 * The RF serial per-bit writer (the callers: the 24-bit poll frame chain
 * at 0802689a (docs/rea/rea_decompile_cks3_rfsend_bootradio_2689a_2d080.c,
 * line 3081 area) and the squelch-serial chain 2692e (param | 0x80)).
 * Per BIT: BRR 0x8000 (SCL low) -> dly10 -> SDA datum (PB9 0x200
 * BSRR/BRR per the top bit, MSB-first) -> dly10 -> BSRR 0x8000 (SCL
 * high) -> dly4.  The 511 [R_n][F_(n+1)] share-s pairs + the F0/R7
 * solos are the signature the port-A journal census matched
 * (512 [R][F] groups, the 64-byte x 8-bit block of the release-frame
 * program class).
 */
void FUN_08026712(byte param_1)

{
  undefined4 uVar1;
  short sVar2;
  byte bVar3;
  bool bVar4;

  for (bVar3 = 0; uVar1 = DAT_08027470, bVar3 < 8; bVar3 = bVar3 + 1) {
    FUN_08023788(DAT_08027470,0x8000);
    sVar2 = 10;
    do {
      bVar4 = sVar2 != 0;
      sVar2 = sVar2 + -1;
    } while (bVar4);
    if ((int)((uint)param_1 << 0x18) < 0) {
      FUN_08023780(DAT_0802746c,0x200);
    }
    else {
      FUN_08023788(DAT_0802746c,0x200);
    }
    param_1 = param_1 << 1;
    sVar2 = 10;
    do {
      bVar4 = sVar2 != 0;
      sVar2 = sVar2 + -1;
    } while (bVar4);
    FUN_08023780(uVar1,0x8000);
    sVar2 = 4;
    do {
      bVar4 = sVar2 != 0;
      sVar2 = sVar2 + -1;
    } while (bVar4);
  }
  return;
}

/* ===== FUN_0802601e (file 0x2201e) =====
 * A DIFFERENT bus family: a width-coded single-wire byte writer
 * (set base.0x2 once, then per-BIT two edges on 0x4000 with the datum
 * encoded in the pulse width: dly6/dly2 for a 1, dly2/dly6 for a 0),
 * LSB-first. NOT the release-frame program path (the 0x200 PB9 SDA +
 * 0x8000 PA15 SCL shapes). Recorded for the ledger to prevent a wrong
 * mapping of the 2601e family onto the tail program frames.
 * (_DAT_08026688 / _DAT_0802668c = the bases; uninterpreted here.)
 */
void FUN_0802601e(undefined4 param_1)

{
  undefined4 uVar1;
  byte bVar2;

  FUN_08023780(_DAT_08026688,2);
  uVar1 = _DAT_0802668c;
  FUN_08023788(_DAT_0802668c,0x4000);
  FUN_08025fc0(6);
  for (bVar2 = 0; bVar2 < 8; bVar2 = bVar2 + 1) {
    if ((int)(param_1 << 0x1f) < 0) {
      FUN_08023780(uVar1,0x4000);
      FUN_08025fa8(6);
      FUN_08023788(uVar1,0x4000);
      FUN_08025fa8(2);
    }
    else {
      FUN_08023780(uVar1,0x4000);
      FUN_08025fa8(2);
      FUN_08023788(uVar1,0x4000);
      FUN_08025fa8(6);
    }
    param_1 = (param_1 & 0xff) >> 1;
  }
  FUN_08023780(uVar1,0x4000);
  return;
}
