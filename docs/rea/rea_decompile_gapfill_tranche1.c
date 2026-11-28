/* rea_decompile_gapfill_tranche1.c — the reachable-gap tranche 1 (76 functions).

Provenance (session 77, 2026-11-28):
  Target  firmware/MAIN-MCU-HG-UV98-V1.0.1-190416.bin
          sha256 733616010b6d647fe806ae79eaf78b90727344819806c05c1d6e83e71e7b66b2
  Tooling REA: the live MCP session (open_binary raw-binary, arch arm,
          entry 0x08004000, provider Ghidra 12.1.4 / ARM:LE:32:v7 with the
          base applied) proved the decompilation surface; the bodies below =
          analyzeHeadless on the same binary with the committed
          ReaCreateDecomp.java (force TMode=1 -> disassemble ->
          createFunction -> decompile), one persistent project in
          /tmp/opencode/ghproj, so this tranche shares the provenance chain
          of the whole existing corpus.
  Scope   the reachability analysis (gapgraph.py: BL closure over
          0x0800D000..0x0802E000 from the recon-source roots + the task
          entries + the IRQ chain) found 217 reachable-but-unmirrored
          functions; 138 already had commits in docs/rea/; this tranche
          captures the remaining 76 corpus gaps so every reachable function
          carries a decompile cite. The 13 'NO FUNCTION' islands
          (0x0800E8E8 .. 0x0802D200) needed the script's island remedy
          (TMode force + createFunction); the rest were directly defined.
  Naming  recovery_fn = the script's placeholder name, as in the whole
          existing corpus.
  Status  DECOMPILE-ONLY cite corpus (input to mirroring; no recon C yet).

*/

REA-RESULT: BEGIN 0800e8e8 (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  undefined4 uVar3;
  undefined4 uVar4;
  
  iVar2 = _DAT_0800ede8;
  FUN_0801d8c0(_DAT_0800ede8,_DAT_0800efac,0x24,param_4,param_3,param_4);
  FUN_0801cc0c(0x30,0x16,iVar2,4,10,3);
  FUN_0801cc0c(0x40,0x16,iVar2 + 10,4,0xd,3);
  FUN_0801cc0c(0x50,0x16,iVar2 + 0x17,4,0xd,3);
  iVar1 = _DAT_0800ea70;
  if (*(byte *)(_DAT_0800ea70 + 0x3f) < 10) {
    FUN_0801cebc(0x30,*(char *)(_DAT_0800ea70 + 0x3f) * '\b' + '\x16',
                 iVar2 + (uint)*(byte *)(_DAT_0800ea70 + 0x3f),1,1,3);
  }
  else if (*(byte *)(_DAT_0800ea70 + 0x3f) < 0x17) {
    FUN_0801cebc(0x40,*(char *)(_DAT_0800ea70 + 0x3f) * '\b' + -0x3a,
                 iVar2 + (uint)*(byte *)(_DAT_0800ea70 + 0x3f),1,1,3);
  }
  else {
    FUN_0801cebc(0x50,*(char *)(_DAT_0800ea70 + 0x3f) * '\b' + '^',
                 iVar2 + (uint)*(byte *)(_DAT_0800ea70 + 0x3f),1,1,3);
  }
  uVar4 = 3;
  FUN_0801cc0c(0x20,2,iVar1 + 2,4,6);
  if (*_DAT_0800ea68 == '\x01') {
    uVar3 = 3;
    FUN_0801cb60(0x5e,0x3c,_DAT_0800f0ec,4);
  }
  else {
    uVar3 = 3;
    FUN_0801cb60(0x5e,0x50,_DAT_0800f208,4);
  }
  return CONCAT44(uVar4,uVar3);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0800fc48 (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(void)

{
  undefined4 in_r3;
  
  FUN_0801cb60(0x40,0x32,_DAT_0800ffc4,4);
  return CONCAT44(in_r3,3);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0800fe48 (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(void)

{
  undefined4 in_r3;
  
  FUN_0801cb60(0x40,0x32,_DAT_0800ffc4,4);
  return CONCAT44(in_r3,3);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080100e4 (GhidraScript)
void recovery_fn(undefined4 param_1)

{
  int iVar1;
  int iVar2;
  ushort uVar3;
  ushort uVar4;
  short sVar5;
  ushort uVar6;
  ushort uVar7;
  char cVar8;
  undefined1 auStack_44 [28];
  undefined4 uStack_28;
  
  iVar2 = DAT_08010e1c;
  iVar1 = DAT_08010a7c;
  sVar5 = 0;
  cVar8 = '\x16';
  uStack_28 = param_1;
  if (*(char *)(DAT_08010a80 + 0x2c) == '\0') {
    if (*DAT_08010a90 == '\x01') {
      FUN_0801cb60(0x30,0x28,DAT_08010e14,4,3);
    }
    else {
      FUN_0801cb60(0x30,0x28,DAT_08010e18,4,3);
    }
  }
  else {
    if ((*(char *)(DAT_08010e1c + 5) == 'O') || (*(char *)(DAT_08010e1c + 5) == 'V')) {
      if ((*(byte *)(DAT_08010a7c + 10) & 3) == 0) {
        *(byte *)(DAT_08010a7c + 10) = *(byte *)(DAT_08010a7c + 10) & 0xfc;
      }
    }
    else if (*(char *)(DAT_08010e1c + 5) == 'A') {
      if ((*(byte *)(DAT_08010a7c + 10) & 3) != 1) {
        FUN_0801cdfc();
        *(byte *)(iVar1 + 10) = *(byte *)(iVar1 + 10) & 0xfc | 1;
      }
    }
    else {
      *(byte *)(DAT_08010a7c + 0xc) = *(byte *)(DAT_08010a7c + 0xc) | 0x20;
      if (*DAT_08010a90 == '\x01') {
        FUN_0801cb60(0x30,0x14,DAT_08010ef0,4,3);
      }
      else {
        FUN_0801cb60(0x30,0x14,DAT_08010a98,4,3);
      }
    }
    if (((*(char *)(iVar2 + 5) == 'A') || (*(char *)(iVar2 + 5) == 'V')) ||
       (*(char *)(iVar2 + 5) == 'O')) {
      if ((*(byte *)(DAT_08010a7c + 0xc) & 0x3f) >> 5 != 0) {
        *(byte *)(DAT_08010a7c + 0xc) = *(byte *)(DAT_08010a7c + 0xc) & 0xdf;
        FUN_0801cb60(0x30,0x14,DAT_08010ef4,4,3);
      }
      uVar3 = FUN_08023598(iVar2);
      uVar6 = 0;
      for (uVar4 = 0; uVar4 < uVar3; uVar4 = uVar4 + 1) {
        uVar7 = uVar6 + 1;
        if (*(char *)(iVar2 + (uint)uVar4) == ',') {
          FUN_0801d9a0(auStack_44,0x19,0);
          sVar5 = sVar5 + 1;
          if (sVar5 == 3) {
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801cb60(1,2,auStack_44,4,3);
            if (1 < uVar7) {
              FUN_0801cd32(1,uVar7 * 8 - 6 & 0xff,(uVar7 & 0xff) * -8 - 0x5c & 0xff,0x10);
            }
          }
          if (sVar5 == 4) {
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801cb60(cVar8 + -2,6,auStack_44,4,2);
            if (1 < uVar7) {
              FUN_0801cd32(cVar8 + -2,uVar6 * 7 + 6 & 0xff,uVar6 * -7 + 0x98 & 0xff,0xc);
            }
            cVar8 = cVar8 + '\x0e';
          }
          else if (sVar5 == 5) {
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801cb60(cVar8,6,auStack_44,4,2);
            if (1 < uVar7) {
              FUN_0801cd32(cVar8,uVar6 * 7 + 6 & 0xff,(-0xf3 - uVar7) * 7 & 0xff,0xc);
            }
            cVar8 = cVar8 + '\x0e';
          }
          else if (sVar5 == 6) {
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801cb60(cVar8,6,auStack_44,4,2);
            if (1 < uVar7) {
              FUN_0801cd32(cVar8,uVar6 * 7 + 6 & 0xff,(-0xf3 - uVar7) * 7 & 0xff,0xc);
            }
            cVar8 = cVar8 + '\x0e';
          }
          else if (sVar5 == 7) {
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801cb60(cVar8,6,auStack_44,4,2);
            if (1 < uVar7) {
              FUN_0801cd32(cVar8,uVar6 * 7 + 6 & 0xff,(-0xf3 - uVar7) * 7 & 0xff,0xc);
            }
            cVar8 = cVar8 + '\x0e';
          }
          else if (sVar5 == 8) {
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801cb60(cVar8,6,auStack_44,4,2);
            if (1 < uVar7) {
              FUN_0801cd32(cVar8,uVar6 * 7 + 6 & 0xff,(-0xf3 - uVar7) * 7 & 0xff,0xc);
            }
            cVar8 = cVar8 + '\x0e';
          }
          else if (sVar5 == 9) {
            cVar8 = '`';
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801cb60(0x60,4,auStack_44,4,2);
            if (1 < uVar7) {
              FUN_0801cd32(0x60,uVar7 * 7 - 3 & 0xff,(-0xe9 - uVar7) * 7 & 0xff,0xc);
            }
          }
          else if (sVar5 == 10) {
            FUN_0801d8c0(auStack_44,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801d8c0(DAT_08011250,(((uint)uVar4 + iVar2) - (uint)uVar7) + 1,uVar7 - 1);
            FUN_0801f738();
          }
          uVar7 = 0;
        }
        uVar6 = uVar7;
      }
    }
    FUN_0801fc50();
    *(byte *)(DAT_08010a7c + 0xc) = *(byte *)(DAT_08010a7c + 0xc) & 0xfd;
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080109bc (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  int iVar2;
  undefined4 in_r3;
  undefined1 auStack_28 [12];
  undefined4 uStack_1c;
  
  iVar1 = DAT_08010a88;
  uStack_1c = in_r3;
  iVar2 = FUN_08023610(DAT_08010a88,&DAT_08010a78,2);
  if (iVar2 == 0) {
    FUN_0801d9a0(auStack_28,10,0);
    iVar2 = DAT_08010a84;
    FUN_080235d0(auStack_28,DAT_080112fc,*(byte *)(DAT_08010a84 + 0x129) + 1);
    FUN_0801cb60(1,6,auStack_28,4,3);
    FUN_0801d072(((uint)*(byte *)(iVar2 + 0x129) % 5) * 0x10 + 0x16,2,DAT_080112f8,4);
    FUN_0801d4f8(0,0x16,0xe,iVar1 + 5,4,2);
    *(byte *)(DAT_08011300 + 0xc) = *(byte *)(DAT_08011300 + 0xc) & 0xfd;
    FUN_0801cd32(0x32,1,0x9e,4);
    FUN_0801fc50();
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801145c (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  char *pcVar3;
  int iVar4;
  undefined4 uVar5;
  
  FUN_08023610(_DAT_080120e8,0x801150c,2,param_4,param_3);
  iVar1 = _DAT_08011f90;
  if ((*(byte *)(_DAT_08011f90 + 0xc) & 0x3f) >> 5 != 0) {
    *(byte *)(_DAT_08011f90 + 0xc) = *(byte *)(_DAT_08011f90 + 0xc) & 0xdf;
  }
  FUN_0801cdfc();
  iVar2 = _DAT_08011f94;
  iVar4 = FUN_08023610(_DAT_08011f94,_DAT_080120ec,7);
  if (iVar4 == 0) {
    uVar5 = 3;
    FUN_0801cb60(0x30,0x2e,_DAT_080120f0,4);
  }
  else {
    if (*(char *)(iVar2 + 8) == '\0') {
      if (*_DAT_080120f4 == '\x01') {
        FUN_0801cb60(1,6,PTR_s_Detailed_08012100,4,3);
      }
      else {
        FUN_0801cb60(1,6,PTR_DAT_08012104,4,3);
      }
    }
    else if (*_DAT_080120f4 == '\x01') {
      FUN_0801cb60(1,6,PTR_s_WX_080120f8,4,3);
    }
    else {
      FUN_0801cb60(1,6,PTR_DAT_080120fc,4,3);
    }
    FUN_0801cb60(1,0x56,PTR_s__08012108,4,3);
    uVar5 = 3;
    FUN_0801cb60(1,0x56,iVar2 + 0x3f,4);
    pcVar3 = _DAT_080120f4;
    if (*(char *)(iVar2 + 8) == '\0') {
      if (*(char *)(_DAT_0801210c + 0x12a) == '\0') {
        FUN_0801f738();
        FUN_0801cd32(0x12,1,0x9e,4);
        pcVar3 = _DAT_080120f4;
        if (*_DAT_080120f4 == '\x01') {
          FUN_0801cb60(0x16,6,PTR_s_SPD__08012110,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,PTR_DAT_08012114,4,3);
        }
        FUN_0801cb60(0x16,0x2e,iVar2 + 0x49,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x26,6,PTR_s_DIS__08012118,4,3);
        }
        else {
          FUN_0801cb60(0x26,6,PTR_DAT_0801211c,4,3);
        }
        FUN_0801cc0c(0x26,0x2e,iVar2 + 0x58,4,7,3);
        FUN_0801cd32(0x26,0x66,0x38,8);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x36,6,PTR_s_ALT__08012120,4,3);
        }
        else {
          FUN_0801cb60(0x36,6,PTR_DAT_08012124,4,3);
        }
        param_4 = 3;
        FUN_0801cc0c(0x36,0x2e,iVar2 + 0x5f,4,8);
        FUN_0801cb60(0x46,6,iVar2 + 0x67,4,3);
        uVar5 = 3;
        FUN_0801cb60(0x56,6,iVar2 + 0x74,4);
      }
      else if (*(char *)(_DAT_0801210c + 0x12a) == '\x01') {
        if (*_DAT_080120f4 == '\x01') {
          FUN_0801cb60(0x16,6,PTR_s_Course___08012128,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,PTR_DAT_0801212c,4,3);
        }
        FUN_0801cb60(0x16,0x4e,iVar2 + 0x81,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x26,6,PTR_s_North___08012130,4,3);
        }
        else {
          FUN_0801cb60(0x26,6,PTR_DAT_08012134,4,3);
        }
        FUN_0801cb60(0x26,0x4e,iVar2 + 0x85,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x36,6,PTR_s_Relative__08012138,4,3);
        }
        else {
          FUN_0801cb60(0x36,6,PTR_DAT_0801213c,4,3);
        }
        FUN_0801cb60(0x36,0x4e,iVar2 + 0x89,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x46,6,PTR_s_DATE__08012140,4,3);
        }
        else {
          FUN_0801cb60(0x46,6,PTR_DAT_08012144,4,3);
        }
        FUN_0801cc0c(0x46,0x2e,iVar2 + 0x8d,4,10,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x56,6,PTR_s_TIME__08012148,4,3);
        }
        else {
          FUN_0801cb60(0x56,6,PTR_DAT_0801214c,4,3);
        }
        param_4 = 3;
        uVar5 = 8;
        FUN_0801cc0c(0x56,0x2e,iVar2 + 0x97,4);
      }
      else if (*(char *)(_DAT_0801210c + 0x12a) == '\x02') {
        if (*_DAT_080120f4 == '\x01') {
          FUN_0801cb60(0x16,6,PTR_s_PATH1__08012150,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,PTR_DAT_08012154,4,3);
        }
        FUN_0801cb60(0x16,0x36,iVar2 + 0x9f,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x26,6,PTR_s_PATH2__08012158,4,3);
        }
        else {
          FUN_0801cb60(0x26,6,PTR_DAT_0801215c,4,3);
        }
        FUN_0801cb60(0x26,0x36,iVar2 + 0xab,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x36,6,PTR_s_PATH3__08012160,4,3);
        }
        else {
          FUN_0801cb60(0x36,6,PTR_DAT_08012164,4,3);
        }
        FUN_0801cb60(0x36,0x36,iVar2 + 0xb7,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x46,6,PTR_s_PATH4__08012168,4,3);
        }
        else {
          FUN_0801cb60(0x46,6,PTR_DAT_0801216c,4,3);
        }
        FUN_0801cb60(0x46,0x36,iVar2 + 0xc3,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x56,6,PTR_s_PATH5__08012170,4,3);
        }
        else {
          FUN_0801cb60(0x56,6,PTR_DAT_08012174,4,3);
        }
        uVar5 = 3;
        FUN_0801cb60(0x56,0x36,iVar2 + 0xcf,4);
      }
      else if (*(char *)(_DAT_0801210c + 0x12a) == '\x03') {
        if (*_DAT_080120f4 == '\x01') {
          FUN_0801cb60(0x16,6,PTR_s_MSG__08012178,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,PTR_DAT_0801217c,4,3);
        }
        uVar5 = 3;
        FUN_0801cb60(0x16,0x2e,iVar2 + 0xdb,4);
      }
    }
    else if (*(char *)(_DAT_0801210c + 0x12a) == '\0') {
      if (*(char *)(_DAT_08012180 + 0x18) == '\0') {
        FUN_0801d334(0x12,1,0x22,0x9e,PTR_DAT_08012184,0x29f8);
        param_4 = 0x29f8;
        FUN_0801d334(0x40,1,0x22,0x9e,PTR_DAT_08012188);
      }
      else {
        FUN_0801d334(0x12,1,0x22,0x9e,PTR_DAT_0801218c,0x29f8);
        param_4 = 0x29f8;
        FUN_0801d334(0x40,1,0x22,0x9e,PTR_DAT_08012190);
      }
      FUN_0801cd32(0x34,1,0x9e,0xc);
      FUN_0801cd32(0x62,1,0x9e,0xc);
      FUN_0801cb60(0x36,1,iVar2 + 9,4,0);
      uVar5 = 0;
      FUN_0801cb60(100,1,iVar2 + 0x24,4);
    }
    else if (*(char *)(_DAT_0801210c + 0x12a) == '\x01') {
      FUN_0801f738();
      FUN_0801cd32(0x12,1,0x9e,4);
      pcVar3 = _DAT_080120f4;
      if (*_DAT_080120f4 == '\x01') {
        FUN_0801cb60(0x16,6,PTR_s_SPD__08012110,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,PTR_DAT_08012114,4,3);
      }
      FUN_0801cb60(0x16,0x2e,iVar2 + 0x49,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x26,6,PTR_s_DIS__08012118,4,3);
      }
      else {
        FUN_0801cb60(0x26,6,PTR_DAT_0801211c,4,3);
      }
      FUN_0801cc0c(0x26,0x2e,iVar2 + 0x58,4,7,3);
      FUN_0801cd32(0x26,0x66,0x38,8);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x36,6,PTR_s_ALT__08012120,4,3);
      }
      else {
        FUN_0801cb60(0x36,6,PTR_DAT_08012124,4,3);
      }
      param_4 = 3;
      FUN_0801cc0c(0x36,0x2e,iVar2 + 0x5f,4,8);
      FUN_0801cb60(0x46,6,iVar2 + 0x67,4,3);
      uVar5 = 3;
      FUN_0801cb60(0x56,6,iVar2 + 0x74,4);
    }
    else if (*(char *)(_DAT_0801210c + 0x12a) == '\x02') {
      if (*_DAT_080120f4 == '\x01') {
        FUN_0801cb60(0x16,6,PTR_s_Course___08012128,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,PTR_DAT_0801212c,4,3);
      }
      FUN_0801cb60(0x16,0x4e,iVar2 + 0x81,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x26,6,PTR_s_North___08012130,4,3);
      }
      else {
        FUN_0801cb60(0x26,6,PTR_DAT_08012134,4,3);
      }
      FUN_0801cb60(0x26,0x4e,iVar2 + 0x85,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x36,6,PTR_s_Relative__08012138,4,3);
      }
      else {
        FUN_0801cb60(0x36,6,PTR_DAT_0801213c,4,3);
      }
      FUN_0801cb60(0x36,0x4e,iVar2 + 0x89,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x46,6,PTR_s_DATE__08012140,4,3);
      }
      else {
        FUN_0801cb60(0x46,6,PTR_DAT_08012144,4,3);
      }
      FUN_0801cc0c(0x46,0x2e,iVar2 + 0x8d,4,10,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x56,6,PTR_s_TIME__08012148,4,3);
      }
      else {
        FUN_0801cb60(0x56,6,PTR_DAT_0801214c,4,3);
      }
      param_4 = 3;
      uVar5 = 8;
      FUN_0801cc0c(0x56,0x2e,iVar2 + 0x97,4);
    }
    else if (*(char *)(_DAT_0801210c + 0x12a) == '\x03') {
      if (*_DAT_080120f4 == '\x01') {
        FUN_0801cb60(0x16,6,PTR_s_PATH1__08012150,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,PTR_DAT_08012154,4,3);
      }
      FUN_0801cb60(0x16,0x36,iVar2 + 0x9f,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x26,6,PTR_s_PATH2__08012158,4,3);
      }
      else {
        FUN_0801cb60(0x26,6,PTR_DAT_0801215c,4,3);
      }
      FUN_0801cb60(0x26,0x36,iVar2 + 0xab,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x36,6,PTR_s_PATH3__08012160,4,3);
      }
      else {
        FUN_0801cb60(0x36,6,PTR_DAT_08012164,4,3);
      }
      FUN_0801cb60(0x36,0x36,iVar2 + 0xb7,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x46,6,PTR_s_PATH4__08012168,4,3);
      }
      else {
        FUN_0801cb60(0x46,6,PTR_DAT_0801216c,4,3);
      }
      FUN_0801cb60(0x46,0x36,iVar2 + 0xc3,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x56,6,PTR_s_PATH5__08012170,4,3);
      }
      else {
        FUN_0801cb60(0x56,6,PTR_DAT_08012174,4,3);
      }
      uVar5 = 3;
      FUN_0801cb60(0x56,0x36,iVar2 + 0xcf,4);
    }
    else if (*(char *)(_DAT_0801210c + 0x12a) == '\x04') {
      if (*_DAT_080120f4 == '\x01') {
        FUN_0801cb60(0x16,6,PTR_s_MSG__08012178,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,PTR_DAT_0801217c,4,3);
      }
      uVar5 = 3;
      FUN_0801cb60(0x16,0x2e,iVar2 + 0xdb,4);
    }
    FUN_0801fc50();
    *(byte *)(iVar1 + 0xc) = *(byte *)(iVar1 + 0xc) & 0xfd;
  }
  FUN_0801fc50();
  *(byte *)(iVar1 + 0xc) = *(byte *)(iVar1 + 0xc) & 0xfd;
  return CONCAT44(param_4,uVar5);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801219c (GhidraScript)
undefined8 recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  char *pcVar3;
  int iVar4;
  undefined4 uVar5;
  
  FUN_08023610(DAT_08012cf4,&DAT_08012250,2,param_4,param_3);
  iVar1 = DAT_08012cf8;
  if ((*(byte *)(DAT_08012cf8 + 0xc) & 0x3f) >> 5 == 0) {
    FUN_0801cdfc();
  }
  else {
    *(byte *)(DAT_08012cf8 + 0xc) = *(byte *)(DAT_08012cf8 + 0xc) & 0xdf;
  }
  iVar2 = DAT_08012cfc;
  iVar4 = FUN_08023610(DAT_08012cfc,DAT_08012d00,7);
  if (iVar4 == 0) {
    uVar5 = 3;
    FUN_0801cb60(0x30,0x2e,DAT_08012d04,4);
  }
  else {
    if (*(char *)(iVar2 + 8) == '\0') {
      if (*DAT_08012d08 == '\x01') {
        FUN_0801cb60(1,6,DAT_08012d14,4,3);
      }
      else {
        FUN_0801cb60(1,6,DAT_08012d18,4,3);
      }
    }
    else if (*DAT_08012d08 == '\x01') {
      FUN_0801cb60(1,6,DAT_08012d0c,4,3);
    }
    else {
      FUN_0801cb60(1,6,DAT_08012d10,4,3);
    }
    FUN_0801cb60(1,0x56,DAT_08012d1c,4,3);
    uVar5 = 3;
    FUN_0801cb60(1,0x56,iVar2 + 0x3f,4);
    pcVar3 = DAT_08012d08;
    if (*(char *)(iVar2 + 8) == '\0') {
      if (*(char *)(DAT_08012d20 + 0x12a) == '\0') {
        FUN_0801f738();
        FUN_0801cd32(0x12,1,0x9e,0x1c);
        FUN_0801cd32(0x2e,1,0x5e,0x40);
        pcVar3 = DAT_08012d08;
        if (*DAT_08012d08 == '\x01') {
          FUN_0801cb60(0x16,6,DAT_08012ef4,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,DAT_08012ef8,4,3);
        }
        FUN_0801cb60(0x16,0x2e,iVar2 + 0x49,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x26,6,DAT_08012efc,4,3);
        }
        else {
          FUN_0801cb60(0x26,6,DAT_08012f00,4,3);
        }
        FUN_0801cc0c(0x26,0x2e,iVar2 + 0x58,4,7,3);
        FUN_0801cd32(0x26,0x66,0x38,8);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x36,6,DAT_08012f04,4,3);
        }
        else {
          FUN_0801cb60(0x36,6,DAT_08012f08,4,3);
        }
        param_4 = 3;
        FUN_0801cc0c(0x36,0x2e,iVar2 + 0x5f,4,8);
        FUN_0801cb60(0x46,6,iVar2 + 0x67,4,3);
        uVar5 = 3;
        FUN_0801cb60(0x56,6,iVar2 + 0x74,4);
      }
      else if (*(char *)(DAT_08012d20 + 0x12a) == '\x01') {
        if (*DAT_08012d08 == '\x01') {
          FUN_0801cb60(0x16,6,DAT_08012fc8,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,DAT_08013008,4,3);
        }
        FUN_0801cb60(0x16,0x4e,iVar2 + 0x81,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x26,6,DAT_0801303c,4,3);
        }
        else {
          FUN_0801cb60(0x26,6,DAT_08013040,4,3);
        }
        FUN_0801cb60(0x26,0x4e,iVar2 + 0x85,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x36,6,DAT_08013080,4,3);
        }
        else {
          FUN_0801cb60(0x36,6,DAT_08013084,4,3);
        }
        FUN_0801cb60(0x36,0x4e,iVar2 + 0x89,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x46,6,DAT_080130bc,4,3);
        }
        else {
          FUN_0801cb60(0x46,6,DAT_080130c0,4,3);
        }
        FUN_0801cc0c(0x46,0x2e,iVar2 + 0x8d,4,10,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x56,6,DAT_080130fc,4,3);
        }
        else {
          FUN_0801cb60(0x56,6,DAT_08013100,4,3);
        }
        param_4 = 3;
        uVar5 = 8;
        FUN_0801cc0c(0x56,0x2e,iVar2 + 0x97,4);
      }
      else if (*(char *)(DAT_08012d20 + 0x12a) == '\x02') {
        if (*DAT_08012d08 == '\x01') {
          FUN_0801cb60(0x16,6,DAT_08013134,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,DAT_08013138,4,3);
        }
        FUN_0801cb60(0x16,0x36,iVar2 + 0x9f,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x26,6,DAT_08013174,4,3);
        }
        else {
          FUN_0801cb60(0x26,6,DAT_08013178,4,3);
        }
        FUN_0801cb60(0x26,0x36,iVar2 + 0xab,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x36,6,DAT_080131ac,4,3);
        }
        else {
          FUN_0801cb60(0x36,6,DAT_080131b0,4,3);
        }
        FUN_0801cb60(0x36,0x36,iVar2 + 0xb7,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x46,6,DAT_080131ec,4,3);
        }
        else {
          FUN_0801cb60(0x46,6,DAT_08013220,4,3);
        }
        FUN_0801cb60(0x46,0x36,iVar2 + 0xc3,4,3);
        if (*pcVar3 == '\x01') {
          FUN_0801cb60(0x56,6,DAT_08013224,4,3);
        }
        else {
          FUN_0801cb60(0x56,6,DAT_08013260,4,3);
        }
        uVar5 = 3;
        FUN_0801cb60(0x56,0x36,iVar2 + 0xcf,4);
      }
      else if (*(char *)(DAT_08012d20 + 0x12a) == '\x03') {
        if (*DAT_08012d08 == '\x01') {
          FUN_0801cb60(0x16,6,DAT_08013264,4,3);
        }
        else {
          FUN_0801cb60(0x16,6,DAT_08013350,4,3);
        }
        uVar5 = 3;
        FUN_0801cb60(0x16,0x2e,iVar2 + 0xdb,4);
      }
    }
    else if (*(char *)(DAT_08012d20 + 0x12a) == '\0') {
      if (*(char *)(DAT_08013268 + 0x18) == '\0') {
        FUN_0801d334(0x12,1,0x22,0x9e,DAT_080132a0,0x29f8);
        param_4 = 0x29f8;
        FUN_0801d334(0x40,1,0x22,0x9e,DAT_080132a4);
      }
      else {
        FUN_0801d334(0x12,1,0x22,0x9e,DAT_080132a8,0x29f8);
        param_4 = 0x29f8;
        FUN_0801d334(0x40,1,0x22,0x9e,DAT_080132e4);
      }
      FUN_0801cd32(0x34,1,0x9e,0xc);
      FUN_0801cb60(0x36,1,iVar2 + 9,4,0);
      FUN_0801cd32(0x62,1,0x9e,0xc);
      uVar5 = 0;
      FUN_0801cb60(100,1,iVar2 + 0x24,4);
    }
    else if (*(char *)(DAT_08012d20 + 0x12a) == '\x01') {
      FUN_0801f738();
      FUN_0801cd32(0x12,1,0x9e,4);
      pcVar3 = DAT_08012d08;
      if (*DAT_08012d08 == '\x01') {
        FUN_0801cb60(0x16,6,DAT_08012ef4,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,DAT_08012ef8,4,3);
      }
      FUN_0801cb60(0x16,0x2e,iVar2 + 0x49,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x26,6,DAT_08012efc,4,3);
      }
      else {
        FUN_0801cb60(0x26,6,DAT_08012f00,4,3);
      }
      FUN_0801cc0c(0x26,0x2e,iVar2 + 0x58,4,7,3);
      FUN_0801cd32(0x26,0x66,0x38,8);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x36,6,DAT_08012f04,4,3);
      }
      else {
        FUN_0801cb60(0x36,6,DAT_08012f08,4,3);
      }
      param_4 = 3;
      FUN_0801cc0c(0x36,0x2e,iVar2 + 0x5f,4,8);
      FUN_0801cb60(0x46,6,iVar2 + 0x67,4,3);
      uVar5 = 3;
      FUN_0801cb60(0x56,6,iVar2 + 0x74,4);
    }
    else if (*(char *)(DAT_08012d20 + 0x12a) == '\x02') {
      if (*DAT_08012d08 == '\x01') {
        FUN_0801cb60(0x16,6,DAT_08012fc8,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,DAT_08013008,4,3);
      }
      FUN_0801cb60(0x16,0x4e,iVar2 + 0x81,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x26,6,DAT_0801303c,4,3);
      }
      else {
        FUN_0801cb60(0x26,6,DAT_08013040,4,3);
      }
      FUN_0801cb60(0x26,0x4e,iVar2 + 0x85,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x36,6,DAT_08013080,4,3);
      }
      else {
        FUN_0801cb60(0x36,6,DAT_08013084,4,3);
      }
      FUN_0801cb60(0x36,0x4e,iVar2 + 0x89,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x46,6,DAT_080130bc,4,3);
      }
      else {
        FUN_0801cb60(0x46,6,DAT_080130c0,4,3);
      }
      FUN_0801cc0c(0x46,0x2e,iVar2 + 0x8d,4,10,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x56,6,DAT_080130fc,4,3);
      }
      else {
        FUN_0801cb60(0x56,6,DAT_08013100,4,3);
      }
      param_4 = 3;
      uVar5 = 8;
      FUN_0801cc0c(0x56,0x2e,iVar2 + 0x97,4);
    }
    else if (*(char *)(DAT_08012d20 + 0x12a) == '\x03') {
      if (*DAT_08012d08 == '\x01') {
        FUN_0801cb60(0x16,6,DAT_08013134,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,DAT_08013138,4,3);
      }
      FUN_0801cb60(0x16,0x36,iVar2 + 0x9f,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x26,6,DAT_08013174,4,3);
      }
      else {
        FUN_0801cb60(0x26,6,DAT_08013178,4,3);
      }
      FUN_0801cb60(0x26,0x36,iVar2 + 0xab,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x36,6,DAT_080131ac,4,3);
      }
      else {
        FUN_0801cb60(0x36,6,DAT_080131b0,4,3);
      }
      FUN_0801cb60(0x36,0x36,iVar2 + 0xb7,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x46,6,DAT_080131ec,4,3);
      }
      else {
        FUN_0801cb60(0x46,6,DAT_08013220,4,3);
      }
      FUN_0801cb60(0x46,0x36,iVar2 + 0xc3,4,3);
      if (*pcVar3 == '\x01') {
        FUN_0801cb60(0x56,6,DAT_08013224,4,3);
      }
      else {
        FUN_0801cb60(0x56,6,DAT_08013260,4,3);
      }
      uVar5 = 3;
      FUN_0801cb60(0x56,0x36,iVar2 + 0xcf,4);
    }
    else if (*(char *)(DAT_08012d20 + 0x12a) == '\x04') {
      if (*DAT_08012d08 == '\x01') {
        FUN_0801cb60(0x16,6,DAT_08013264,4,3);
      }
      else {
        FUN_0801cb60(0x16,6,DAT_08013350,4,3);
      }
      uVar5 = 3;
      FUN_0801cb60(0x16,0x2e,iVar2 + 0xdb,4);
    }
    FUN_0801fc50();
    *(byte *)(iVar1 + 0xc) = *(byte *)(iVar1 + 0xc) & 0xfd;
  }
  return CONCAT44(param_4,uVar5);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08012f0c (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  undefined4 uVar2;
  uint uVar3;
  
  uVar2 = DAT_0801359c;
  iVar1 = DAT_08013268;
  if (*(char *)(DAT_08013268 + 0x2c) == '\0') {
    if (-1 < *(char *)(DAT_08013590 + 0xc)) {
      FUN_0801f970();
      FUN_0801cd32(1,0x5a,0x10,0x10);
    }
    FUN_080238d4();
    FUN_08023788(DAT_0801359c,0x2000);
  }
  else {
    FUN_08023780(DAT_0801359c,0x2000);
    FUN_08023810();
    if (*(char *)(iVar1 + 0x2c) == '\x01') {
      uVar3 = FUN_0801a8aa(DAT_080135a0);
      if (uVar3 / DAT_080135a4 < 400) {
        FUN_08023788(uVar2,0x8000);
      }
      else {
        FUN_08023780(uVar2,0x8000);
      }
    }
    else {
      uVar3 = FUN_0801a8aa(DAT_080135a8);
      if (uVar3 / DAT_080135a4 < 400) {
        FUN_08023788(uVar2,0x8000);
      }
      else {
        FUN_08023780(uVar2,0x8000);
      }
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080134b4 (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  undefined4 uVar1;
  int iVar2;
  undefined4 uStack_28;
  undefined4 uStack_24;
  undefined4 uStack_20;
  undefined4 uStack_1c;
  undefined4 uStack_18;
  undefined4 uStack_14;
  undefined4 uStack_10;
  
  uStack_18 = param_2;
  uStack_14 = param_3;
  uStack_10 = param_4;
  FUN_0801cdfc();
  uVar1 = _DAT_08013608;
  iVar2 = FUN_08023610(_DAT_08013608,_DAT_0801360c,7);
  if (iVar2 == 0) {
    if (*_DAT_080135b4 == 1) {
      uStack_18 = 3;
      FUN_0801cb60(0x30,0x23,PTR_s_SUCCESS__08013e48,4);
    }
    else {
      uStack_18 = 3;
      FUN_0801cb60(0x30,0x23,PTR_DAT_08013e4c,4);
    }
  }
  else {
    iVar2 = FUN_08023610(uVar1,PTR_s__F00_OK_08013e50,7);
    if (iVar2 == 0) {
      if (*_DAT_080135b4 == 1) {
        uStack_18 = 3;
        FUN_0801cb60(0x30,0x23,PTR_s_SUCCESS__08013e48,4);
      }
      else {
        uStack_18 = 3;
        FUN_0801cb60(0x30,0x23,PTR_DAT_08013e4c,4);
      }
      uStack_14 = 3;
      uStack_18 = 9;
      FUN_0801cc0c(1,4,PTR_s__08013e54,4);
      FUN_08014128(0);
    }
    else {
      func_0x08014d06(4,1,*(undefined4 *)(_DAT_080135fc + (uint)*_DAT_080135b4 * 8));
      func_0x0801d8e0(&uStack_28,_DAT_080135b8,0x14);
      func_0x08014d5e(uStack_28,uStack_24,uStack_20,uStack_1c);
    }
  }
  return CONCAT44(uStack_14,uStack_18);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08014128 (GhidraScript)
void recovery_fn(char param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  undefined1 auStack_3c [20];
  undefined4 uStack_28;
  
  uStack_28 = param_4;
  FUN_0801d9a0(DAT_080144ac,1000,0);
  FUN_0801d9a0(DAT_080144e8,200,0);
  FUN_0801d9a0(auStack_3c,0x14,0);
  iVar1 = DAT_080144a8;
  *(byte *)(DAT_080144a8 + 9) = *(byte *)(DAT_080144a8 + 9) & 0xfe;
  *DAT_080144f0 = 0;
  FUN_0801d9a0(DAT_080144f4,0x32,0);
  iVar2 = DAT_080144c8;
  if (param_1 == '\0') {
    FUN_08023eaa(DAT_080144f8,6);
  }
  else if (param_1 == '\x01') {
    FUN_0801a702();
  }
  else if (param_1 == '\x02') {
    FUN_08023eaa(DAT_080144fc,6);
  }
  else if (param_1 == '\x05') {
    *(byte *)(iVar1 + 0xb) = *(byte *)(iVar1 + 0xb) | 0x40;
    iVar1 = DAT_080144c8;
    *(undefined2 *)(DAT_080144c8 + 0x135) = 0;
    FUN_080235d0(auStack_3c,DAT_08014500,*(byte *)(iVar1 + 0x129) / 5);
    FUN_08023eaa(auStack_3c,6);
  }
  else if (param_1 == '\x06') {
    *(undefined1 *)(DAT_080144c8 + 0x12a) = 0;
    *(byte *)(iVar1 + 0xb) = *(byte *)(iVar1 + 0xb) | 0x80;
    *(undefined2 *)(iVar2 + 0x135) = 0;
    FUN_080235d0(auStack_3c,DAT_08014504,*(undefined1 *)(iVar2 + 0x129));
    FUN_08023eaa(auStack_3c,6);
  }
  else if (param_1 == '\x03') {
    *(byte *)(iVar1 + 10) = *(byte *)(iVar1 + 10) & 0xdf;
    FUN_08023eaa(DAT_08014508,6);
  }
  else if (param_1 == '\x04') {
    FUN_08023eaa(DAT_0801450c,6);
  }
  else if (param_1 == '\a') {
    FUN_08023eaa(DAT_08014510,6);
  }
  else if (param_1 == '\b') {
    FUN_08023eaa(DAT_08014514,6);
  }
  else if (param_1 == '\v') {
    FUN_08023eaa(DAT_08014518,6);
  }
  else if (param_1 == '\f') {
    FUN_08023eaa(DAT_0801451c,6);
  }
  else if ((param_1 != '\r') && (param_1 != '\x0e')) {
    if (param_1 == '\x0f') {
      FUN_08023eaa(DAT_08014520,6);
    }
    else if (param_1 == '\x10') {
      FUN_08023eaa(DAT_08014524,6);
    }
    else if (param_1 == '\x11') {
      FUN_08023eaa(DAT_08014528,6);
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08014530 (GhidraScript)
void recovery_fn(char param_1)

{
  char *pcVar1;
  int iVar2;
  
  iVar2 = DAT_08014f38;
  pcVar1 = DAT_08014f34;
  if ((*DAT_08014f34 == '\0') && (param_1 != '\0')) {
    *(undefined1 *)(DAT_08014f38 + 0xf0) = *(undefined1 *)(DAT_08014f3c + 0x40);
    FUN_0801d8c0(DAT_08014f44,DAT_08014f40 + (uint)*(byte *)(iVar2 + 0xf0) * 0x1e,0x1e);
  }
  pcVar1[2] = '\x01';
  *pcVar1 = param_1;
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080147cc (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(byte param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  int iVar3;
  undefined4 uStack_24;
  undefined4 uStack_20;
  undefined4 uStack_1c;
  undefined4 uStack_18;
  undefined4 uStack_14;
  
  iVar1 = DAT_08014f38;
  *(char *)(DAT_08014f38 + 1) = *(char *)(DAT_08014f38 + 1) + '\x01';
  if (2 < *(byte *)(iVar1 + 1)) {
    *(undefined1 *)(iVar1 + 1) = 0;
  }
  iVar2 = DAT_08014f48;
  uStack_18 = param_3;
  uStack_14 = param_4;
  if (*(char *)(iVar1 + 1) == '\x01') {
    if (param_1 == 0) {
      *(undefined1 *)(iVar1 + 1) = 0;
      goto LAB_0801494e;
    }
    *(undefined1 *)(DAT_08014f48 + 0x10) = 0;
    *(ushort *)(iVar2 + 0x12) = (ushort)param_1;
    if ((*(short *)(iVar2 + 0x12) != 0) &&
       (*(ushort *)(iVar2 + 0x12) <= (ushort)(*(byte *)(iVar2 + 3) + 1))) {
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
      iVar3 = _DAT_08014f58;
      *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12) + -1;
      if (*DAT_08014f34 == '6') {
        *(undefined1 *)(iVar1 + 0x131) = *(undefined1 *)(iVar3 + 2);
      }
      FUN_0801b15c(iVar3,4,*(undefined1 *)(iVar2 + 3));
    }
  }
  else if (*(char *)(iVar1 + 1) == '\x02') {
    *(ushort *)(DAT_08014f48 + 0x12) = *(short *)(DAT_08014f48 + 0x12) * 10 + (ushort)param_1;
    if ((*(short *)(iVar2 + 0x12) == 0) ||
       ((ushort)(*(byte *)(iVar2 + 3) + 1) < *(ushort *)(iVar2 + 0x12))) {
      *(undefined1 *)(iVar2 + 0x10) = 0;
      *(ushort *)(iVar2 + 0x12) = (ushort)param_1;
      *(undefined1 *)(iVar1 + 1) = 1;
      if ((*(short *)(iVar2 + 0x12) != 0) &&
         (*(ushort *)(iVar2 + 0x12) <= (ushort)(*(byte *)(iVar2 + 3) + 1))) {
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
        iVar3 = _DAT_08014f58;
        *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12) + -1;
        if (*DAT_08014f34 == '6') {
          *(undefined1 *)(iVar1 + 0x131) = *(undefined1 *)(iVar3 + 2);
        }
        FUN_0801b15c(iVar3,4,*(undefined1 *)(iVar2 + 3));
      }
    }
    else {
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
      iVar3 = _DAT_08014f58;
      *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12) + -1;
      if (*DAT_08014f34 == '6') {
        *(undefined1 *)(iVar1 + 0x131) = *(undefined1 *)(iVar3 + 2);
      }
      FUN_0801b15c(iVar3,4,*(undefined1 *)(iVar2 + 3));
      *(undefined1 *)(iVar1 + 1) = 0;
    }
  }
  DAT_08014f34[2] = '\x01';
LAB_0801494e:
  return CONCAT44(uStack_14,uStack_18);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08014950 (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(byte param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  int iVar3;
  undefined4 uStack_24;
  undefined4 uStack_20;
  undefined4 uStack_1c;
  undefined4 uStack_18;
  undefined4 uStack_14;
  
  iVar1 = DAT_08014f38;
  *(char *)(DAT_08014f38 + 1) = *(char *)(DAT_08014f38 + 1) + '\x01';
  if (2 < *(byte *)(iVar1 + 1)) {
    *(undefined1 *)(iVar1 + 1) = 0;
  }
  iVar2 = DAT_08014f48;
  uStack_18 = param_3;
  uStack_14 = param_4;
  if (*(char *)(iVar1 + 1) == '\x01') {
    *(undefined1 *)(DAT_08014f48 + 0x10) = 0;
    *(ushort *)(iVar2 + 0x12) = (ushort)param_1;
    if (*(ushort *)(iVar2 + 0x12) <= (ushort)*(byte *)(iVar2 + 3)) {
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
      iVar1 = _DAT_08014f58;
      *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
      FUN_0801b15c(iVar1,4,*(undefined1 *)(iVar2 + 3));
    }
  }
  else if (*(char *)(iVar1 + 1) == '\x02') {
    *(ushort *)(DAT_08014f48 + 0x12) = *(short *)(DAT_08014f48 + 0x12) * 10 + (ushort)param_1;
    if ((ushort)*(byte *)(iVar2 + 3) < *(ushort *)(iVar2 + 0x12)) {
      *(ushort *)(iVar2 + 0x12) = (ushort)param_1;
      *(undefined1 *)(iVar2 + 0x10) = 0;
      *(undefined1 *)(iVar1 + 1) = 1;
      if (*(ushort *)(iVar2 + 0x12) <= (ushort)*(byte *)(iVar2 + 3)) {
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
        iVar1 = _DAT_08014f58;
        *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
        FUN_0801b15c(iVar1,4,*(undefined1 *)(iVar2 + 3));
      }
    }
    else {
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
      iVar3 = _DAT_08014f58;
      *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
      FUN_0801b15c(iVar3,4,*(undefined1 *)(iVar2 + 3));
      *(undefined1 *)(iVar1 + 1) = 0;
    }
  }
  *(undefined1 *)(DAT_08014f34 + 2) = 1;
  return CONCAT44(uStack_14,uStack_18);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08014a7a (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(byte param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  int iVar3;
  undefined4 uStack_24;
  undefined4 uStack_20;
  undefined4 uStack_1c;
  undefined4 uStack_18;
  undefined4 uStack_14;
  
  iVar1 = DAT_08014f38;
  *(char *)(DAT_08014f38 + 1) = *(char *)(DAT_08014f38 + 1) + '\x01';
  if (3 < *(byte *)(iVar1 + 1)) {
    *(undefined1 *)(iVar1 + 1) = 0;
  }
  iVar2 = DAT_08014f48;
  uStack_18 = param_3;
  uStack_14 = param_4;
  if (*(char *)(iVar1 + 1) == '\x01') {
    *(undefined1 *)(DAT_08014f48 + 0x10) = 0;
    *(ushort *)(iVar2 + 0x12) = (ushort)param_1;
    if (*(ushort *)(iVar2 + 0x12) <= (ushort)*(byte *)(iVar2 + 3)) {
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
      iVar1 = _DAT_08014f58;
      *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
      FUN_0801b15c(iVar1,4,*(undefined1 *)(iVar2 + 3));
    }
  }
  else if (*(char *)(iVar1 + 1) == '\x02') {
    *(ushort *)(DAT_08014f48 + 0x12) = *(short *)(DAT_08014f48 + 0x12) * 10 + (ushort)param_1;
    if ((ushort)*(byte *)(iVar2 + 3) < *(ushort *)(iVar2 + 0x12)) {
      *(ushort *)(iVar2 + 0x12) = (ushort)param_1;
      *(undefined1 *)(iVar2 + 0x10) = 0;
      *(undefined1 *)(iVar1 + 1) = 1;
      if (*(ushort *)(iVar2 + 0x12) <= (ushort)*(byte *)(iVar2 + 3)) {
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
        iVar1 = _DAT_08014f58;
        *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
        FUN_0801b15c(iVar1,4,*(undefined1 *)(iVar2 + 3));
      }
    }
    else {
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
      iVar1 = _DAT_08014f58;
      *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
      FUN_0801b15c(iVar1,4,*(undefined1 *)(iVar2 + 3));
    }
  }
  else if (*(char *)(iVar1 + 1) == '\x03') {
    *(ushort *)(DAT_08014f48 + 0x12) = *(short *)(DAT_08014f48 + 0x12) * 10 + (ushort)param_1;
    if ((ushort)*(byte *)(iVar2 + 3) < *(ushort *)(iVar2 + 0x12)) {
      *(undefined1 *)(iVar2 + 0x10) = 0;
      *(ushort *)(iVar2 + 0x12) = (ushort)param_1;
      *(undefined1 *)(iVar1 + 1) = 0;
      if (*(ushort *)(iVar2 + 0x12) <= (ushort)*(byte *)(iVar2 + 3)) {
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
        func_0x0801d8e0(&uStack_24,iVar2,0x14);
        func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
        iVar1 = _DAT_08014f58;
        *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
        FUN_0801b15c(iVar1,4,*(undefined1 *)(iVar2 + 3));
      }
    }
    else {
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(0,uStack_24,uStack_20,uStack_1c);
      func_0x0801d8e0(&uStack_24,iVar2,0x14);
      func_0x0801cfd0(1,uStack_24,uStack_20,uStack_1c);
      iVar3 = _DAT_08014f58;
      *(char *)(_DAT_08014f58 + 2) = (char)*(undefined2 *)(iVar2 + 0x12);
      FUN_0801b15c(iVar3,4,*(undefined1 *)(iVar2 + 3));
      *(undefined1 *)(iVar1 + 1) = 0;
    }
  }
  *(undefined1 *)(DAT_08014f34 + 2) = 1;
  return CONCAT44(uStack_14,uStack_18);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08014cd4 (GhidraScript)
undefined8 recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  undefined4 uVar1;
  undefined4 uStack_1c;
  undefined4 uStack_18;
  undefined4 uStack_14;
  undefined4 uStack_10;
  undefined4 uStack_c;
  
  uVar1 = DAT_08014f48;
  uStack_10 = param_3;
  uStack_c = param_4;
  FUN_0801d8e0(&uStack_1c,DAT_08014f48,0x14);
  FUN_0801cfd0(0,uStack_1c,uStack_18,uStack_14);
  FUN_0801d8e0(&uStack_1c,uVar1,0x14);
  FUN_0801cfd0(1,uStack_1c,uStack_18,uStack_14);
  FUN_0801460c();
  return CONCAT44(uStack_c,uStack_10);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080197a6 (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(void)

{
  undefined4 in_r3;
  undefined4 uVar1;
  
  if (*DAT_08019d98 == '\x01') {
    FUN_0801cb60(0x18,10,PTR_s_Radio_Version__0801a358,4,3);
    FUN_0801cb60(0x48,10,PTR_s_APRS_Version__0801a35c,4,3);
  }
  else {
    FUN_0801cb60(0x18,10,PTR_DAT_0801a360,4,3);
    FUN_0801cb60(0x48,10,PTR_DAT_0801a364,4,3);
  }
  FUN_0801cb60(0x28,10,PTR_s_V1_0_1_190416_0801a368,4,3);
  uVar1 = 3;
  FUN_0801cb60(0x58,10,_DAT_0801a36c,4);
  return CONCAT44(in_r3,uVar1);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801983e (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined8 recovery_fn(void)

{
  undefined4 in_r3;
  undefined4 uVar1;
  
  if (*DAT_08019d98 == '\x01') {
    FUN_0801cb60(0x20,0x1e,_DAT_0801a370,4,3);
  }
  else {
    FUN_0801cb60(0x20,0x1e,PTR_DAT_0801a364,4,3);
  }
  uVar1 = 3;
  FUN_0801cb60(0x40,10,_DAT_0801a36c,4);
  return CONCAT44(in_r3,uVar1);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08019d4c (GhidraScript)
undefined4 recovery_fn(void)

{
  int iVar1;
  undefined4 in_r3;
  undefined4 uStack_10;
  
  iVar1 = DAT_0801a388;
  if (*(char *)(DAT_0801a388 + 0xc) == '\x01') {
    FUN_0801e286();
    uStack_10 = 4;
    FUN_0801d3b4(0x3f,0,0xa0,1);
    FUN_0801e28e();
    FUN_08022930(*(undefined1 *)(iVar1 + 0x40));
    FUN_08022a24();
  }
  else {
    FUN_0801e2d0(*(undefined1 *)(DAT_0801a388 + 0x40));
    uStack_10 = in_r3;
  }
  return uStack_10;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801a69c (GhidraScript)
undefined4 recovery_fn(undefined1 *param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  
  iVar1 = DAT_0801b2d0;
  FUN_0801b074(DAT_0801b2d0,0);
  *param_1 = *(undefined1 *)(iVar1 + 2);
  FUN_0801a6ea();
  recovery_fn();
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801a7d4 (GhidraScript)
undefined4 recovery_fn(ushort param_1,int param_2,undefined4 param_3,undefined4 param_4)

{
  FUN_0801a3a8((param_1 - 1) * 0x10,param_2,0x10);
  FUN_0801f154(*(undefined2 *)(param_2 + 8),param_2 + 0x10);
  FUN_0801f154(*(undefined2 *)(param_2 + 10),param_2 + 0x11);
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801b15c (GhidraScript)
void recovery_fn(byte *param_1,byte param_2,byte param_3)

{
  param_1[3] = param_2;
  param_1[4] = param_3;
  if (param_1[2] < param_2) {
    if (param_3 < param_2) {
      *param_1 = param_3;
    }
    else {
      *param_1 = param_2;
    }
    param_1[1] = param_1[2];
  }
  else {
    *param_1 = param_1[2];
  }
  FUN_0801b074(param_1,1);
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801b198 (GhidraScript)
undefined4 recovery_fn(char param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  
  FUN_08014582();
  FUN_0801cdfc();
  *(undefined1 *)(DAT_0801b594 + 1) = 0;
  iVar1 = DAT_0801b2d8;
  *(byte *)(DAT_0801b2d8 + 9) = *(byte *)(DAT_0801b2d8 + 9) & 0xe7;
  *(byte *)(iVar1 + 9) = *(byte *)(iVar1 + 9) | 0xc0;
  *(byte *)(iVar1 + 0xb) = *(byte *)(iVar1 + 0xb) & 0xfe;
  *(undefined1 *)(DAT_0801b968 + 0x10) = 0;
  *(byte *)(iVar1 + 9) = *(byte *)(iVar1 + 9) & 0xfe;
  iVar1 = DAT_0801b2d4;
  if (*(char *)(DAT_0801b2d4 + 8) == '\x01') {
    recovery_fn(*(undefined1 *)(DAT_0801b2d4 + 0x41),DAT_0801b5a4);
  }
  else {
    FUN_0801a76c(0,DAT_0801b5a4);
  }
  if (*(char *)(iVar1 + 9) == '\x01') {
    recovery_fn(*(undefined1 *)(iVar1 + 0x42),DAT_0801b96c);
  }
  else {
    FUN_0801a76c(1,DAT_0801b96c);
  }
  if ((*(char *)(iVar1 + 0xc) == '\x01') && (param_1 == '\0')) {
    FUN_0801d3b4(0x3f,0,0xa0,1,4);
    param_4 = 4;
    FUN_0801d3b4(0x6e,0,0xa0,1);
  }
  FUN_0801cd32(1,1,0x9e,0x10);
  if (param_1 == '\0') {
    recovery_fn(0);
    FUN_0801da10();
    recovery_fn(0xff);
  }
  else if (param_1 == '\x01') {
    recovery_fn(0x67);
    recovery_fn(0xff);
  }
  else if (param_1 == '\x02') {
    recovery_fn(0x68);
    recovery_fn(0xff);
  }
  else if (param_1 == '\x03') {
    recovery_fn(0x69);
    recovery_fn(0xff);
  }
  else {
    recovery_fn(0);
    FUN_0801da10();
    recovery_fn(0xff);
  }
  FUN_08022a98();
  *(undefined1 *)(DAT_0801b95c + 2) = 0;
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801cc0c (GhidraScript)
undefined8
recovery_fn(uint param_1,uint param_2,byte *param_3,undefined1 param_4,byte param_5,byte param_6)

{
  byte bVar1;
  undefined4 uStack_28;
  uint uStack_24;
  uint uStack_20;
  uint uStack_1c;
  
  if ((*(byte *)(DAT_0801d688 + 8) & 1) == 0) {
    uStack_20 = param_1;
    uStack_1c = param_2;
    FUN_0801d840(1);
    bVar1 = 0;
    while (((bVar1 < param_5 && (*param_3 != 0)) && (*param_3 != 0xff))) {
      if (*DAT_0801d4f4 == 'X') {
        if (0x80 < *param_3) {
          *param_3 = 0x78;
        }
        FUN_0801c99e(&uStack_20,&uStack_1c,param_6);
        if (*param_3 < 10) {
          *param_3 = *param_3 + 0x30;
        }
        FUN_0801c95e(uStack_20 & 0xff,uStack_1c & 0xff,param_3,param_4);
        param_3 = param_3 + 1;
        FUN_0801cac0(&uStack_20,&uStack_1c,param_6);
      }
      else if ((*param_3 < 0x81) || (param_3[1] < 0x81)) {
        FUN_0801c99e(&uStack_20,&uStack_1c,param_6);
        if (*param_3 < 10) {
          *param_3 = *param_3 + 0x30;
        }
        FUN_0801c95e(uStack_20 & 0xff,uStack_1c & 0xff,param_3,param_4);
        param_3 = param_3 + 1;
        FUN_0801cac0(&uStack_20,&uStack_1c,param_6);
      }
      else {
        FUN_0801c914(uStack_20 & 0xff,uStack_1c & 0xff,param_3,param_4);
        param_3 = param_3 + 2;
        uStack_1c = CONCAT31(uStack_1c._1_3_,(char)uStack_1c + '\x10');
        bVar1 = bVar1 + 1;
      }
      uStack_24 = (uint)param_6;
      uStack_28 = 0;
      bVar1 = bVar1 + 1;
    }
    FUN_0801d840(0);
  }
  return CONCAT44(uStack_24,uStack_28);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801cdfc (GhidraScript)
undefined4 recovery_fn(void)

{
  undefined4 unaff_r7;
  
  FUN_0801cd32(0x12,1,0x9e,0x5c);
  return unaff_r7;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801cf5e (GhidraScript)
undefined8 recovery_fn(undefined1 param_1,char *param_2,uint param_3,uint param_4)

{
  undefined4 uVar1;
  uint uVar2;
  byte bVar3;
  char cVar4;
  char *pcVar5;
  uint uVar6;
  
  bVar3 = 0;
  cVar4 = '\x03';
  pcVar5 = param_2;
  uVar2 = param_3;
  if ((*(byte *)(DAT_0801d688 + 8) & 1) == 0) {
    uVar6 = param_4;
    FUN_0801d840(1);
    for (; (*param_2 != '\0' && (bVar3 < 0x14)); bVar3 = bVar3 + 1) {
      uVar1 = FUN_08028f8c(param_2,param_4 & 0xff);
      uVar2 = param_4 & 0xff;
      pcVar5 = (char *)0x1;
      FUN_0801bfb8(param_1,cVar4,uVar1,param_3 & 0xff,1,uVar2,uVar6);
      param_2 = param_2 + 1;
      cVar4 = cVar4 + '\b';
    }
    FUN_0801d840(0);
  }
  return CONCAT44(uVar2,pcVar5);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801d072 (GhidraScript)
undefined8 recovery_fn(uint param_1,uint param_2,byte *param_3,char param_4)

{
  undefined1 uVar1;
  undefined4 uVar3;
  ushort uVar4;
  ushort uVar5;
  uint uVar6;
  undefined2 uVar7;
  uint unaff_r8;
  undefined2 uVar8;
  undefined1 uVar2;
  
  if ((*(byte *)(DAT_0801d688 + 8) & 1) == 0) {
    FUN_0801d840(1);
    uVar3 = DAT_0801d834;
    if (param_4 == '\0') {
      uVar7 = 0xefbe;
      unaff_r8 = 0;
    }
    else if (param_4 == '\x04') {
      if (*(char *)(DAT_0801d830 + 0x18) == '\0') {
        uVar7 = 0;
        unaff_r8 = 0xefbe;
      }
      else {
        uVar7 = 0xefbe;
        unaff_r8 = 0;
      }
    }
    else if (param_4 == '\x05') {
      if (*(char *)(DAT_0801d830 + 0x18) == '\0') {
        uVar7 = 0x13a2;
        unaff_r8 = 0xefbe;
      }
      else {
        uVar7 = 0x13a2;
        unaff_r8 = 0;
      }
    }
    else if (param_4 == '\x03') {
      if (*(char *)(DAT_0801d830 + 0x18) == '\0') {
        uVar7 = 0xf800;
        unaff_r8 = 0xefbe;
      }
      else {
        uVar7 = 0xf800;
        unaff_r8 = 0;
      }
    }
    else {
      uVar7 = 0x1f;
    }
    FUN_08023788(DAT_0801d834,2);
    FUN_0801b9c8(param_1 & 0xff,param_2 & 0xff,((uint)param_3[1] + (param_1 & 0xff)) - 1 & 0xffff,
                 ((uint)*param_3 + (param_2 & 0xff)) - 1 & 0xffff);
    FUN_0801ba6a(0x2c);
    if (*param_3 == 0x40) {
      if (*(char *)(DAT_0801d830 + 0x18) == '\0') {
        uVar8 = 0xefbe;
        uVar7 = 0;
      }
      else {
        uVar8 = 0;
        uVar7 = 0xefbe;
      }
      for (uVar5 = 0; uVar5 < 8; uVar5 = uVar5 + 1) {
        for (uVar6 = 0; (uVar6 & 0xffff) < 8; uVar6 = uVar6 + 1) {
          for (uVar4 = uVar5 * 0x40; (uint)uVar4 < (uVar5 + 1) * 0x40; uVar4 = uVar4 + 1) {
            if (((uint)param_3[uVar4 + 3] & 1 << (uVar6 & 0xff)) == 0) {
              FUN_0801ba8c((char)((ushort)uVar7 >> 8));
              FUN_0801ba8c((char)uVar7);
            }
            else {
              FUN_0801ba8c((char)((ushort)uVar8 >> 8));
              FUN_0801ba8c((char)uVar8);
            }
          }
        }
      }
    }
    else {
      uVar1 = (undefined1)uVar7;
      uVar2 = (undefined1)((ushort)uVar7 >> 8);
      if (param_3[1] < 9) {
        for (uVar6 = 0; (uVar6 & 0xffff) < (uint)param_3[1]; uVar6 = uVar6 + 1) {
          for (uVar5 = 0; uVar5 < *param_3; uVar5 = uVar5 + 1) {
            if (((uint)param_3[uVar5 + 3] & 1 << (uVar6 & 0xff)) == 0) {
              FUN_0801ba8c((unaff_r8 & 0xffff) >> 8);
              FUN_0801ba8c(unaff_r8 & 0xff);
            }
            else {
              FUN_0801ba8c(uVar2);
              FUN_0801ba8c(uVar1);
            }
          }
        }
      }
      else {
        for (uVar6 = 0; (uVar6 & 0xffff) < 8; uVar6 = uVar6 + 1) {
          for (uVar5 = 0; uVar5 < *param_3; uVar5 = uVar5 + 1) {
            if (((uint)param_3[uVar5 + 3] & 1 << (uVar6 & 0xff)) == 0) {
              FUN_0801ba8c((unaff_r8 & 0xffff) >> 8);
              FUN_0801ba8c(unaff_r8 & 0xff);
            }
            else {
              FUN_0801ba8c(uVar2);
              FUN_0801ba8c(uVar1);
            }
          }
        }
        for (uVar6 = 0; (int)(uVar6 & 0xffff) < (int)(param_3[1] - 8); uVar6 = uVar6 + 1) {
          for (uVar5 = (ushort)*param_3; uVar5 < (ushort)((ushort)*param_3 * 2); uVar5 = uVar5 + 1)
          {
            if (((uint)param_3[uVar5 + 3] & 1 << (uVar6 & 0xff)) == 0) {
              FUN_0801ba8c((unaff_r8 & 0xffff) >> 8);
              FUN_0801ba8c(unaff_r8 & 0xff);
            }
            else {
              FUN_0801ba8c(uVar2);
              FUN_0801ba8c(uVar1);
            }
          }
        }
      }
    }
    FUN_08023780(uVar3,2);
    FUN_0801d840(0);
  }
  return CONCAT44(param_2,param_1);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801db54 (GhidraScript)
void recovery_fn(byte param_1)

{
  undefined4 uVar1;
  
  if (*DAT_0801e2c4 == '\0') {
    if (*(char *)(DAT_0801e2c8 + 0xc) == '\x01') {
      if (param_1 == 0) {
        if ((*(byte *)(DAT_0801e5cc + 2) & 0x3f) >> 4 == 1) {
          uVar1 = FUN_0801db28(0,*(byte *)(DAT_0801e7d8 + 0xc) & 1);
          recovery_fn(0x32,0x1e,uVar1,4);
        }
        else {
          uVar1 = FUN_0801db28(0,1);
          recovery_fn(0x32,0x1e,uVar1,4);
        }
      }
      else if ((*(byte *)(DAT_0801e5cc + 2) & 0x3f) >> 4 == 2) {
        uVar1 = FUN_0801db28(1,*(byte *)(DAT_0801e7d8 + 0x2a) & 1);
        recovery_fn(0x61,0x1e,uVar1,4);
      }
      else {
        uVar1 = FUN_0801db28(0,1);
        recovery_fn(0x61,0x1e,uVar1,4);
      }
    }
    else if ((*(byte *)(DAT_0801e5cc + 2) & 0x3f) >> 4 == 0) {
      uVar1 = FUN_0801db28(0,1);
      recovery_fn(0x55,0x1e,uVar1,4);
    }
    else {
      uVar1 = FUN_0801db28(0,*(byte *)(DAT_0801e7d8 + (uint)param_1 * 0x1e + 0xc) & 1);
      recovery_fn(0x55,0x1e,uVar1,4);
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801deb6 (GhidraScript)
void recovery_fn(void)

{
  ushort uVar1;
  byte *pbVar2;
  int iVar3;
  int iVar4;
  
  iVar4 = DAT_0801e5cc;
  iVar3 = DAT_0801e2cc;
  pbVar2 = DAT_0801e2c8;
  if (((*DAT_0801e2c8 != 0) && (*DAT_0801e5d8 == '\0' && *DAT_0801e5dc == '\0')) &&
     ((*(byte *)(DAT_0801e5cc + 2) & 7) >> 2 == 0)) {
    if ((*(short *)(DAT_0801e2cc + 0x103) == 10) && ((*(byte *)(DAT_0801e5cc + 4) & 3) >> 1 != 0)) {
      FUN_08024d3c(1);
      FUN_0801baa4(10);
      FUN_08024d3c(0);
    }
    uVar1 = *(ushort *)(iVar3 + 0x103);
    *(ushort *)(iVar3 + 0x103) = uVar1 + 1;
    if ((ushort)((ushort)*pbVar2 * 10) < uVar1) {
      *(undefined2 *)(iVar3 + 0x103) = 0;
      FUN_08023788(DAT_0801e7dc,0x2000);
      FUN_080229fa();
      if ((*(byte *)(iVar4 + 4) & 3) >> 1 == 0) {
        *(byte *)(iVar4 + 4) = *(byte *)(iVar4 + 4) | 2;
        FUN_08024cf8(0);
      }
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801df70 (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  int iVar2;
  char cVar3;
  
  iVar2 = DAT_0801e5cc;
  if ((((((*(byte *)(DAT_0801e5cc + 2) & 7) >> 2 == 0) && (*(char *)(DAT_0801e2cc + 0x10d) != '\0'))
       && (*(char *)(DAT_0801e2cc + 0x10e) != '\0')) &&
      ((*DAT_0801e5d8 == '\0' && *DAT_0801e5dc == '\0' && (*DAT_0801e9f8 == -1)))) &&
     (((*(byte *)(DAT_0801e5cc + 8) & 0xc) == 0 &&
      ((*DAT_0801e9fc == '\0' && ((*(byte *)(DAT_0801e5cc + 8) & 3) >> 1 != 0)))))) {
    cVar3 = FUN_0801f28e(*(undefined1 *)(DAT_0801e7d8 + 3));
    *(byte *)(iVar2 + 8) = *(byte *)(iVar2 + 8) & 0xfd;
    iVar1 = DAT_0801e2c8;
    if (((*(byte *)(iVar2 + 2) & 3) >> 1 == 0) || (*(char *)(DAT_0801e2c8 + 0xc) != '\x01')) {
      FUN_0801e240(*(undefined1 *)(DAT_0801e2c8 + 0x40));
      if (cVar3 == '\x01') {
        *(byte *)(iVar2 + 5) = *(byte *)(iVar2 + 5) | 2;
        FUN_08022044(*(undefined1 *)(iVar1 + 0x40),1,0);
      }
      else {
        *(byte *)(iVar2 + 5) = *(byte *)(iVar2 + 5) | 4;
        FUN_08022044(*(undefined1 *)(iVar1 + 0x40),0,0);
      }
    }
    else {
      FUN_0801e240(0);
      FUN_0801e240(1);
      if (cVar3 == '\x01') {
        *(byte *)(iVar2 + 5) = *(byte *)(iVar2 + 5) | 2;
        FUN_08022044(0,1,0);
        *(byte *)(iVar2 + 5) = *(byte *)(iVar2 + 5) | 4;
        FUN_08022044(1,0,0);
      }
      else {
        *(byte *)(iVar2 + 5) = *(byte *)(iVar2 + 5) | 4;
        FUN_08022044(0,0,0);
        *(byte *)(iVar2 + 5) = *(byte *)(iVar2 + 5) | 2;
        FUN_08022044(1,1,0);
      }
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801e09c (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  int iVar2;
  int iVar3;
  
  iVar3 = DAT_0801e5cc;
  iVar2 = DAT_0801e2cc;
  iVar1 = DAT_0801e2c8;
  if (*(char *)(DAT_0801e2c8 + 0x1a) != '\0') {
    if (((*(byte *)(DAT_0801e5cc + 4) & 0x3f) >> 5 == 0) &&
       ((*(byte *)(DAT_0801e5cc + 2) & 7) >> 2 != 0)) {
      *(short *)(DAT_0801e2cc + 0x84) = *(short *)(DAT_0801e2cc + 0x84) + 1;
      if (*(char *)(iVar1 + 0x1b) != '\0') {
        if ((*(byte *)(DAT_0801e7d8 + (uint)*(byte *)(iVar1 + 0x40) * 0x1e + 0xc) & 1) == 0) {
          if ((uint)*(ushort *)(iVar2 + 0x84) ==
              ((uint)*(byte *)(iVar1 + 0x1a) * 0xf - (uint)*(byte *)(iVar1 + 0x1b)) * 2) {
            FUN_08020fa4(1);
          }
        }
        else if ((uint)*(ushort *)(iVar2 + 0x84) == (0xf - (uint)*(byte *)(iVar1 + 0x1b)) * 2) {
          FUN_08020fa4(1);
        }
      }
      if ((ushort)((ushort)*(byte *)(iVar1 + 0x1a) * 0x1e) < *(ushort *)(iVar2 + 0x84)) {
        *(byte *)(iVar3 + 4) = *(byte *)(iVar3 + 4) | 0x20;
        FUN_08024a1a();
        FUN_080260a4(*DAT_0801e5b4,0x1c);
        *(byte *)(iVar3 + 2) = *(byte *)(iVar3 + 2) | 4;
        *(byte *)(iVar3 + 4) = *(byte *)(iVar3 + 4) | 0x20;
        *(undefined1 *)(iVar2 + 0x114) = 0x1e;
      }
    }
    if (((int)((*(byte *)(iVar3 + 2) & 4) << 0x1d) < 0) &&
       ((int)((*(byte *)(iVar3 + 4) & 0x20) << 0x1a) < 0)) {
      if ((*(byte *)(iVar3 + 8) & 0x7f) >> 6 == 0) {
        *(byte *)(iVar3 + 8) = *(byte *)(iVar3 + 8) | 0x40;
        FUN_08024d18(1);
      }
      else {
        *(byte *)(iVar3 + 8) = *(byte *)(iVar3 + 8) & 0xbf;
        FUN_08024d18(0);
      }
    }
    FUN_0801df58();
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801e1a0 (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  int iVar2;
  
  iVar2 = DAT_0801e2cc;
  iVar1 = DAT_0801e2c8;
  if (*(char *)(DAT_0801e2c8 + 0x1f) == '\0') {
    *(short *)(DAT_0801e2cc + 0x25) = *(short *)(DAT_0801e2cc + 0x25) + 1;
    if (((ushort)((*(byte *)(iVar1 + 0x3b) + 5) * 2) <= *(ushort *)(iVar2 + 0x25)) &&
       (*(char *)(iVar1 + 0x2f) == '\0')) {
      *(undefined1 *)(iVar1 + 0x2f) = 1;
      FUN_0801fc50();
      if ((((*DAT_0801e2c4 != '\0') &&
           (((*DAT_0801e2c4 != ')' && (*DAT_0801e2c4 != '*')) && (*DAT_0801e2c4 != '{')))) &&
          (((*DAT_0801e2c4 != 'g' && (*DAT_0801e2c4 != 'h')) && (*DAT_0801e2c4 != 'i')))) &&
         (*DAT_0801e2c4 != 'j')) {
        recovery_fn();
        recovery_fn(0);
        recovery_fn(*DAT_0801e9f8);
        *(undefined2 *)(iVar2 + 0x25) = 0;
      }
    }
    if ((*DAT_0801e5cc & 7) >> 2 != 0) {
      *(int *)(iVar2 + 0x21) = *(int *)(iVar2 + 0x21) + 1;
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801f104 (GhidraScript)
void recovery_fn(byte param_1)

{
  if (*(char *)((uint)param_1 + DAT_0801fc4c + 8) == '\x01') {
    FUN_0801a800(*(undefined1 *)((uint)param_1 + DAT_0801fc4c + 0x41),
                 DAT_0801f968 + (uint)param_1 * 0x1e);
  }
  else {
    FUN_0801a7aa(param_1,DAT_0801f968 + (uint)param_1 * 0x1e);
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801f3bc (GhidraScript)
int recovery_fn(uint param_1,uint param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  uint uStack_20;
  uint uStack_1c;
  undefined4 uStack_18;
  undefined4 uStack_14;
  
  iVar1 = (param_2 & 0xffff) * (param_1 / (param_2 & 0xffff));
  uStack_20 = param_1;
  uStack_1c = param_2;
  uStack_18 = param_3;
  uStack_14 = param_4;
  FUN_080235d0(&uStack_20,DAT_0801fdd4,iVar1);
  FUN_0801a52c(param_3,&uStack_20,8);
  FUN_0801a4dc(param_3,4);
  return iVar1;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801fb5e (GhidraScript)
/* WARNING: Globals starting with '_' overlap smaller symbols at the same address */

undefined4 recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  int iVar2;
  byte unaff_r5;
  
  if ((((*DAT_0801fdd8 != 'g') && (*DAT_0801fdd8 != 'i')) && (*DAT_0801fdd8 != 'j')) &&
     (*(char *)(DAT_0801fdd0 + 0x168) == '\0')) {
    func_0x0801fb26();
    iVar1 = FUN_08023610(param_1,0x801fdc4,1);
    if (iVar1 == 0) {
      if (*(byte *)(DAT_080203b0 + 9) >> 6 == 0) {
        unaff_r5 = 0;
      }
    }
    else {
      iVar1 = FUN_08023610(param_1,0x801fdc8,1);
      if (iVar1 == 0) {
        unaff_r5 = 1;
      }
      else {
        iVar1 = FUN_08023610(param_1,0x801fdcc,1);
        if (iVar1 != 0) {
          return param_4;
        }
        unaff_r5 = 2;
      }
    }
    iVar1 = DAT_080203b0;
    if (*(byte *)(DAT_080203b0 + 9) >> 6 != unaff_r5) {
      *(byte *)(DAT_080203b0 + 9) = *(byte *)(DAT_080203b0 + 9) & 0x3f | unaff_r5 << 6;
      iVar2 = FUN_08023610(param_1,0x801fdc4,1);
      if (iVar2 == 0) {
        if (*(byte *)(iVar1 + 9) >> 6 == 0) {
          FUN_0801cd32(1,0x5a,0x10,0x10);
        }
      }
      else {
        iVar1 = FUN_08023610(param_1,0x801fdc8,1);
        if (iVar1 == 0) {
          FUN_0801d072(1,0x5a,_DAT_080203c0,3);
        }
        else {
          FUN_0801d072(1,0x5a,_DAT_080203c0,4);
        }
      }
    }
  }
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0801fc50 (GhidraScript)
undefined4 recovery_fn(void)

{
  undefined4 unaff_r7;
  
  if ((((*DAT_0801fdd8 == 'g') || (*DAT_0801fdd8 == 'h')) || (*DAT_0801fdd8 == 'i')) ||
     (*DAT_0801fdd8 == 'j')) {
    if (*(char *)(DAT_080203c4 + 0x2f) == '\0') {
      FUN_0801cd32(0x6f,0x48,0x10,0x10);
    }
    else {
      recovery_fn(0x6f,0x48,DAT_080203c8,4);
    }
  }
  else if (*(char *)(DAT_080203c4 + 0x2f) == '\0') {
    FUN_0801cd32(1,0x78,0x10,0x10);
    FUN_0801cd32(0x6f,0x48,0x10,0x10);
  }
  else {
    recovery_fn(1,0x78,DAT_080203c8,4);
  }
  return unaff_r7;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080200b0 (GhidraScript)
undefined4 recovery_fn(byte *param_1,char param_2,ushort param_3,char param_4)

{
  int iVar1;
  undefined1 auStack_40 [32];
  
  FUN_0801d9a0(auStack_40,0x20,0);
  if (param_4 == '\0') {
    iVar1 = FUN_08023610(DAT_080209c4,auStack_40,0x20);
    if (iVar1 == 0) {
      return 0;
    }
  }
  else {
    iVar1 = FUN_08023610(DAT_080209c0,auStack_40,5);
    if (iVar1 == 0) {
      return 0;
    }
  }
  if (param_2 == '\v') {
    while (iVar1 = FUN_0801fd1e(*param_1,param_4), iVar1 == 0) {
      *param_1 = *param_1 + 1;
      if (param_3 < *param_1) {
        *param_1 = 1;
      }
    }
  }
  else if (param_2 == '\f') {
    while (iVar1 = FUN_0801fd1e(*param_1,param_4), iVar1 == 0) {
      *param_1 = *param_1 - 1;
      if ((*param_1 == 0) || (param_3 < *param_1)) {
        *param_1 = (byte)param_3;
      }
    }
  }
  return 1;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08020bfe (GhidraScript)
void recovery_fn(short *param_1,byte param_2,char param_3)

{
  short sVar1;
  
  if (param_3 == '\0') {
    *param_1 = -1;
  }
  else if (param_3 == '\x01') {
    sVar1 = FUN_0801a426(*(undefined4 *)
                          (*(int *)(DAT_08021658 + (uint)*DAT_0802165c * 8) + (uint)param_2 * 4),5);
    *param_1 = sVar1;
  }
  else if (param_3 == '\x02') {
    sVar1 = FUN_0801a3fa(*(undefined4 *)
                          (*(int *)(DAT_08021660 + (uint)*DAT_0802165c * 8) + (uint)param_2 * 4),5);
    *param_1 = sVar1;
    *param_1 = *param_1 + 0x2800;
  }
  else if (param_3 == '\x03') {
    sVar1 = FUN_0801a3fa(*(undefined4 *)
                          (*(int *)(DAT_08021660 + (uint)*DAT_0802165c * 8) + (uint)param_2 * 4),5);
    *param_1 = sVar1;
    *param_1 = *param_1 + -0x5800;
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08020e78 (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  char *pcVar2;
  char *pcVar3;
  
  iVar1 = DAT_08020fa0;
  if ((*DAT_08021668 == '\0') && ((*(byte *)(DAT_08020fa0 + 9) & 7) >> 2 == 0)) {
    *(byte *)(DAT_08020fa0 + 9) = *(byte *)(DAT_08020fa0 + 9) | 4;
    pcVar3 = DAT_08021088;
    if ((*DAT_08021088 != '\0') && ((*(byte *)(iVar1 + 5) & 3) >> 1 != 0)) {
      FUN_08025780(0,1,0);
    }
    pcVar2 = DAT_08021080;
    if ((*DAT_08021080 != '\0') && ((*(byte *)(iVar1 + 5) & 3) >> 1 != 0)) {
      FUN_08025780(1,0,0);
    }
    if (*(char *)(DAT_0802107c + 0x39) == '\0') {
      FUN_08024d3c(1);
      FUN_0801baa4(0x32);
      FUN_08024d3c(0);
      FUN_0801baa4(200);
      FUN_08024d3c(1);
      FUN_0801baa4(0x32);
      FUN_08024d3c(0);
    }
    else {
      FUN_08029468(600,0x4b0);
      FUN_08024d3c(1);
      FUN_0801baa4(0x32);
      FUN_08024d3c(0);
      FUN_08029454();
      FUN_0801baa4(200);
      FUN_08029468(600,0x4b0);
      FUN_08024d3c(1);
      FUN_0801baa4(0x32);
      FUN_08029454();
      FUN_08024d3c(0);
    }
    if ((*pcVar3 != '\0') && ((*(byte *)(iVar1 + 5) & 3) >> 1 != 0)) {
      *(byte *)(iVar1 + 5) = *(byte *)(iVar1 + 5) & 0xfd;
      *DAT_0802108c = 0;
    }
    if ((*pcVar2 != '\0') && ((*(byte *)(iVar1 + 5) & 7) >> 2 != 0)) {
      *(byte *)(iVar1 + 5) = *(byte *)(iVar1 + 5) & 0xfb;
      *DAT_08021084 = 0;
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0802166c (GhidraScript)
undefined4 recovery_fn(char param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  byte *pbVar1;
  int iVar2;
  int iVar3;
  undefined1 *puVar4;
  byte bVar5;
  undefined2 uVar6;
  
  iVar3 = DAT_08021b9c;
  iVar2 = DAT_08021b98;
  pbVar1 = DAT_08021b94;
  if ((*DAT_08021b94 & 0x7f) >> 6 == 0) {
    if (param_1 == '\0') {
      if ((*DAT_08021bb0 == '\0') && (*DAT_08021bb4 == '\0')) {
        *(undefined2 *)(DAT_08021b9c + 0xd7) = 0;
        pbVar1[0xb] = pbVar1[0xb] & 0xf7;
        *(undefined2 *)(iVar3 + 0xd9) = 0;
        pbVar1[8] = pbVar1[8] | 4;
        iVar2 = DAT_08021b98;
        bVar5 = FUN_0801f28e(*(undefined1 *)
                              (DAT_08021ba8 + (uint)*(byte *)(DAT_08021b98 + 0x40) * 0x1e + 3));
        FUN_08023780(DAT_0802203c,2);
        FUN_08025780(*(undefined1 *)(iVar2 + 0x40),bVar5,1);
        puVar4 = DAT_08022318;
        *DAT_08022318 = 0x57;
        *(undefined2 *)(puVar4 + 2) = 0x1c17;
        FUN_0802689a(bVar5,puVar4);
        *puVar4 = 0x79;
        *(undefined2 *)(puVar4 + 2) = 0xcc00;
        FUN_0802689a(bVar5,puVar4);
        *puVar4 = 0x35;
        *(undefined2 *)(puVar4 + 2) = *DAT_0802231c;
        FUN_0802689a(bVar5,puVar4);
        uVar6 = FUN_0802692e(bVar5,0x30);
        *(undefined2 *)(iVar3 + (uint)bVar5 * 2 + 0x11a) = uVar6;
        *puVar4 = 0x30;
        *(ushort *)(puVar4 + 2) = *(ushort *)(iVar3 + (uint)bVar5 * 2 + 0x11a) & 0xff7f;
        FUN_0802689a(bVar5,puVar4);
      }
    }
    else if (param_1 == '\x01') {
      if ((*DAT_08021bb0 == '\0') && (*DAT_08021bb4 == '\0')) {
        *(undefined2 *)(DAT_08021b9c + 0xd7) = 0;
        pbVar1[8] = pbVar1[8] | 8;
        pbVar1[0xb] = pbVar1[0xb] & 0xf7;
        *(undefined2 *)(iVar3 + 0xd9) = 0;
        pbVar1[8] = pbVar1[8] | 4;
        iVar2 = DAT_08021b98;
        bVar5 = FUN_0801f28e(*(undefined1 *)
                              (DAT_08021ba8 + (uint)*(byte *)(DAT_08021b98 + 0x40) * 0x1e + 3));
        FUN_08023780(DAT_0802203c,2);
        FUN_08025780(*(undefined1 *)(iVar2 + 0x40),bVar5,1);
        puVar4 = DAT_08022318;
        *DAT_08022318 = 0x57;
        *(undefined2 *)(puVar4 + 2) = 0x1c17;
        FUN_0802689a(bVar5,puVar4);
        *puVar4 = 0x79;
        *(undefined2 *)(puVar4 + 2) = 0xcc00;
        FUN_0802689a(bVar5,puVar4);
        *puVar4 = 0x35;
        *(undefined2 *)(puVar4 + 2) = *DAT_0802231c;
        FUN_0802689a(bVar5,puVar4);
        uVar6 = FUN_0802692e(bVar5,0x30);
        *(undefined2 *)(iVar3 + (uint)bVar5 * 2 + 0x11a) = uVar6;
        *puVar4 = 0x30;
        *(ushort *)(puVar4 + 2) = *(ushort *)(iVar3 + (uint)bVar5 * 2 + 0x11a) & 0xff7f;
        FUN_0802689a(bVar5,puVar4);
      }
    }
    else if (param_1 == '\x02') {
      if ((DAT_08021b94[6] & 0x1f) >> 4 == 0) {
        DAT_08021b94[6] = DAT_08021b94[6] | 0x10;
        FUN_08023780(DAT_0802203c,0x4000);
      }
      else {
        DAT_08021b94[6] = DAT_08021b94[6] & 0xef;
        FUN_08023788(DAT_0802203c,0x4000);
      }
    }
    else if (param_1 == '\x03') {
      if ((*(byte *)((uint)*(byte *)(DAT_08021b98 + 0x40) * 0x1e + DAT_08021ba8 + 0xc) & 1) == 0) {
        *(byte *)((uint)*(byte *)(DAT_08021b98 + 0x40) * 0x1e + DAT_08021ba8 + 0xc) =
             *(byte *)((uint)*(byte *)(DAT_08021b98 + 0x40) * 0x1e + DAT_08021ba8 + 0xc) | 1;
      }
      else {
        *(byte *)((uint)*(byte *)(DAT_08021b98 + 0x40) * 0x1e + DAT_08021ba8 + 0xc) =
             *(byte *)((uint)*(byte *)(DAT_08021b98 + 0x40) * 0x1e + DAT_08021ba8 + 0xc) & 0xfe;
      }
      recovery_fn(*(undefined1 *)(iVar2 + 0x40));
      FUN_0801e296(*(undefined1 *)(iVar2 + 0x40));
    }
    else if (param_1 == '\x04') {
      FUN_08022cb4();
    }
    else if (param_1 == '\x05') {
      if (*(char *)((uint)*(byte *)(DAT_08021b98 + 0x40) + DAT_08021b9c + 0xbc) == '\0') {
        *(undefined1 *)(DAT_08021b9c + (uint)*(byte *)(DAT_08021b98 + 0x40) + 0xbc) = 1;
      }
      else {
        *(undefined1 *)(DAT_08021b9c + (uint)*(byte *)(DAT_08021b98 + 0x40) + 0xbc) = 0;
      }
      FUN_0801e296(*(undefined1 *)(iVar2 + 0x40));
    }
  }
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08021a94 (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  int iVar2;
  char cVar3;
  undefined4 uStack_34;
  undefined4 uStack_30;
  undefined4 uStack_2c;
  
  iVar2 = DAT_08021ba8;
  iVar1 = DAT_08021b9c;
  cVar3 = FUN_0801f28e(*(undefined1 *)
                        ((uint)*(byte *)(DAT_08021b9c + 0xf0) * 0x1e + DAT_08021ba8 + 3));
  if (cVar3 == '\x01') {
    if (((*(byte *)(DAT_08021b94 + 7) & 1) != 0) && (*DAT_08021bb0 != '\0')) {
      if (*DAT_080225d8 == '\0') {
        cVar3 = *(char *)(iVar1 + 0x108);
        *(char *)(iVar1 + 0x108) = cVar3 + '\x01';
        if (cVar3 == '\x14') {
          *(undefined1 *)(iVar1 + 0x108) = 0;
          FUN_08021bb8(*(undefined1 *)(iVar1 + 0x76));
          FUN_0801d8c0(&uStack_34,iVar2 + (uint)*(byte *)(iVar1 + 0xf0) * 0x1e,0x1e);
          FUN_0801ab36(*(undefined1 *)(iVar1 + 0xf0),uStack_34,uStack_30,uStack_2c);
        }
      }
      else {
        *(byte *)(DAT_08021b94 + 7) = *(byte *)(DAT_08021b94 + 7) & 0xfe;
        FUN_080190bc(0xff);
      }
    }
  }
  else if (((*(byte *)(DAT_08021b94 + 7) & 1) != 0) && (*DAT_08021bb4 != '\0')) {
    if (*DAT_08022738 == '\0') {
      cVar3 = *(char *)(iVar1 + 0x108);
      *(char *)(iVar1 + 0x108) = cVar3 + '\x01';
      if (cVar3 == '\x14') {
        *(undefined1 *)(iVar1 + 0x108) = 0;
        FUN_08021bb8(*(undefined1 *)(iVar1 + 0x76));
        FUN_0801d8c0(&uStack_34,iVar2 + (uint)*(byte *)(iVar1 + 0xf0) * 0x1e,0x1e);
        FUN_0801ab36(*(undefined1 *)(iVar1 + 0xf0),uStack_34,uStack_30,uStack_2c);
      }
    }
    else {
      *(byte *)(DAT_08021b94 + 7) = *(byte *)(DAT_08021b94 + 7) & 0xfe;
      FUN_080190bc(0xff);
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08022044 (GhidraScript)
void recovery_fn(byte param_1,char param_2,char param_3)

{
  int iVar1;
  char *pcVar2;
  
  pcVar2 = DAT_08022a94;
  iVar1 = DAT_08022a90;
  if (((((*(byte *)(DAT_08022a90 + 2) & 7) >> 2 == 0) ||
       ((*(char *)(DAT_080226ec + 0x10d) != '\0' && (*(char *)(DAT_080226ec + 0x10e) != '\0')))) &&
      ((*(byte *)(DAT_08022a90 + 8) & 0xc) == 0)) && (*DAT_08022a94 == '\0')) {
    if (param_2 == '\x01') {
      if (param_3 == '\x01') {
        if ((-1 < (int)((uint)*(byte *)(DAT_08022a90 + 5) << 0x1e)) &&
           (-1 < (int)((uint)*(byte *)(DAT_08022a90 + 10) << 0x19))) {
          *(byte *)(DAT_08022a90 + 5) = *(byte *)(DAT_08022a90 + 5) | 2;
          if (((*(char *)(DAT_08022b60 + 0x2d) == '\x01') && (param_1 == 0)) ||
             ((*(char *)(DAT_08022b60 + 0x2e) == '\x01' && (param_1 == 1)))) {
            FUN_08025780(param_1,1,0);
          }
          else {
            FUN_08025780(param_1,1,1);
          }
          FUN_080278e8(1,(*(byte *)(DAT_080226f0 + (uint)param_1 * 0x1e + 0xc) & 3) >> 1);
          FUN_0801baa4(0x50);
          if ((*(byte *)(iVar1 + 2) & 7) >> 2 == 0) {
            FUN_08023780(DAT_08022b64,2);
          }
        }
      }
      else if (((*(byte *)(DAT_08022a90 + 6) & 0x3f) >> 5 == 0) &&
              ((*(byte *)(DAT_08022a90 + 5) & 3) >> 1 != 0)) {
        *(byte *)(DAT_08022a90 + 5) = *(byte *)(DAT_08022a90 + 5) & 0xfd;
        FUN_08025780(param_1,1,0);
        FUN_08027926(1,(*(byte *)(DAT_080226f0 + (uint)param_1 * 0x1e + 0xc) & 3) >> 1);
        if (((*DAT_08022ba4 == '\0' && *DAT_08022ba8 == '\0') && (*pcVar2 == '\0')) ||
           ((*(byte *)(iVar1 + 2) & 7) >> 2 != 0)) {
          FUN_08023788(DAT_08022b64,2);
          *(ushort *)(DAT_080226ec + 0x10f) = (*(byte *)(DAT_08022b60 + 0x1c) + 1) * 0x7d;
        }
      }
    }
    else if (param_3 == '\x01') {
      if ((-1 < (int)((uint)*(byte *)(DAT_08022a90 + 5) << 0x1d)) &&
         (-1 < (int)((uint)*(byte *)(DAT_08022a90 + 10) << 0x18))) {
        *(byte *)(DAT_08022a90 + 5) = *(byte *)(DAT_08022a90 + 5) | 4;
        if (((*(char *)(DAT_08022b60 + 0x2d) == '\x01') && (param_1 == 0)) ||
           ((*(char *)(DAT_08022b60 + 0x2e) == '\x01' && (param_1 == 1)))) {
          FUN_08025780(param_1,param_2,0);
        }
        else {
          FUN_08025780(param_1,param_2,1);
        }
        FUN_080278e8(param_2,(*(byte *)(DAT_080226f0 + (uint)param_1 * 0x1e + 0xc) & 3) >> 1);
        FUN_0801baa4(0x50);
        if ((*(byte *)(iVar1 + 2) & 7) >> 2 == 0) {
          FUN_08023780(DAT_08022b64,2);
        }
      }
    }
    else if (((*(byte *)(DAT_08022a90 + 6) & 0x3f) >> 5 == 0) &&
            ((*(byte *)(DAT_08022a90 + 5) & 7) >> 2 != 0)) {
      *(byte *)(DAT_08022a90 + 5) = *(byte *)(DAT_08022a90 + 5) & 0xfb;
      FUN_08025780(param_1,param_2,0);
      FUN_08027926(param_2,(*(byte *)(DAT_080226f0 + (uint)param_1 * 0x1e + 0xc) & 3) >> 1);
      if (((*DAT_08022ba4 == '\0' && *DAT_08022ba8 == '\0') && (*pcVar2 == '\0')) ||
         ((*(byte *)(iVar1 + 2) & 7) >> 2 != 0)) {
        FUN_08023788(DAT_08022b64,2);
        *(ushort *)(DAT_080226ec + 0x10f) = (*(byte *)(DAT_08022b60 + 0x1c) + 1) * 0x7d;
      }
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08022320 (GhidraScript)
undefined4 recovery_fn(void)

{
  byte bVar1;
  short sVar2;
  int iVar3;
  int iVar4;
  undefined1 *puVar5;
  undefined1 uVar6;
  undefined4 in_r3;
  
  iVar4 = DAT_08022a90;
  iVar3 = DAT_080226ec;
  if ((*(byte *)(DAT_08022a90 + 0xb) & 0xf) >> 3 != 0) {
    sVar2 = *(short *)(DAT_080226ec + 0xd9);
    *(short *)(DAT_080226ec + 0xd9) = sVar2 + 1;
    if (sVar2 != 0x4e2) {
      return in_r3;
    }
    *(byte *)(iVar4 + 0xb) = *(byte *)(iVar4 + 0xb) & 0xf7;
    *(undefined2 *)(iVar3 + 0xd9) = 0;
    if ((*(byte *)(iVar4 + 8) & 0xf) >> 3 == 0) {
      if ((*(byte *)(iVar4 + 8) & 7) >> 2 != 0) {
        recovery_fn(0);
      }
    }
    else {
      recovery_fn(1);
    }
  }
  iVar3 = DAT_080226ec;
  if ((*(byte *)(iVar4 + 8) & 0xf) >> 3 == 0) {
    if (((*(byte *)(iVar4 + 8) & 7) >> 2 != 0) &&
       (sVar2 = *(short *)(DAT_080226ec + 0xd7), *(short *)(DAT_080226ec + 0xd7) = sVar2 + 1,
       sVar2 == 0x28a)) {
      FUN_080242b8();
      *(byte *)(iVar4 + 0xb) = *(byte *)(iVar4 + 0xb) | 8;
      return in_r3;
    }
  }
  else {
    sVar2 = *(short *)(DAT_080226ec + 0xd7);
    *(short *)(DAT_080226ec + 0xd7) = sVar2 + 1;
    if (sVar2 == 0x28a) {
      *(undefined2 *)(iVar3 + 0xd7) = 0;
      if (*(char *)(iVar4 + 5) < '\0') {
        *(byte *)(iVar4 + 5) = *(byte *)(iVar4 + 5) & 0x7f;
        FUN_080242b8();
        *(byte *)(iVar4 + 0xb) = *(byte *)(iVar4 + 0xb) | 8;
        return in_r3;
      }
      *(byte *)(iVar4 + 5) = *(byte *)(iVar4 + 5) | 0x80;
      FUN_080242b8();
      FUN_0802195a();
    }
  }
  iVar3 = DAT_080226ec;
  if ((*(byte *)(iVar4 + 8) & 0xc) != 0) {
    if ((*(byte *)(iVar4 + 5) & 0x7f) >> 6 == 0) {
      *(char *)(DAT_080226ec + 0xd4) = *(char *)(DAT_080226ec + 0xd4) + '\x01';
      if (*(char *)(iVar3 + 0xd4) == '\x12') {
        *(byte *)(iVar4 + 5) = *(byte *)(iVar4 + 5) | 0x40;
      }
    }
    else {
      *(char *)(DAT_080226ec + 0xd4) = *(char *)(DAT_080226ec + 0xd4) + -1;
      if (*(char *)(iVar3 + 0xd4) == '\0') {
        *(byte *)(iVar4 + 5) = *(byte *)(iVar4 + 5) & 0xbf;
      }
    }
    iVar3 = DAT_080226ec;
    if (*(char *)(DAT_080226ec + 0xd5) == '\0') {
      bVar1 = *(byte *)(DAT_080226ec + 0xd6);
      *(byte *)(DAT_080226ec + 0xd6) = bVar1 + 1;
      if (0x14 < bVar1) {
        *(undefined1 *)(iVar3 + 0xd6) = 0;
        *(undefined1 *)(iVar3 + 0xd5) = 1;
        FUN_08024d3c(1);
        FUN_08024d18(0);
      }
    }
    else {
      bVar1 = *(byte *)(DAT_080226ec + 0xd6);
      *(byte *)(DAT_080226ec + 0xd6) = bVar1 + 1;
      if (0x14 < bVar1) {
        *(undefined1 *)(iVar3 + 0xd6) = 0;
        *(undefined1 *)(iVar3 + 0xd5) = 0;
        FUN_08024d3c(0);
        FUN_08024d18(1);
      }
    }
    uVar6 = FUN_0801f28e(*(undefined1 *)
                          (DAT_080226f0 + (uint)*(byte *)(DAT_08022b60 + 0x40) * 0x1e + 3));
    puVar5 = DAT_08023058;
    *DAT_08023058 = 0x35;
    *(undefined2 *)(puVar5 + 2) = *(undefined2 *)(DAT_0802305c + (uint)*(byte *)(iVar3 + 0xd4) * 2);
    FUN_0802689a(uVar6);
  }
  return in_r3;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080224f4 (GhidraScript)
void recovery_fn(void)

{
  byte bVar1;
  int iVar2;
  int iVar3;
  int iVar4;
  
  iVar3 = DAT_08022a90;
  iVar2 = DAT_080226ec;
  if (((((*DAT_08023060 == '\0') || (*DAT_08023060 == ')')) || (*DAT_08023060 == '*')) ||
      ((*DAT_08023060 == '{' || (*DAT_08023060 == 'g')))) ||
     ((*DAT_08023060 == 'h' || ((*DAT_08023060 == 'i' || (*DAT_08023060 == 'j')))))) {
    if ((*DAT_08023060 == '\0') && (*(char *)(DAT_080226ec + 1) != '\0')) {
      bVar1 = *(byte *)(DAT_080226ec + 0x124);
      *(byte *)(DAT_080226ec + 0x124) = bVar1 + 1;
      iVar3 = DAT_08022b60;
      if ((*(byte *)(DAT_08022b60 + 0x3c) + 5) * 2 < (uint)bVar1) {
        *(undefined1 *)(iVar2 + 0x124) = 0;
        FUN_0801e296(*(undefined1 *)(iVar3 + 0x40));
      }
    }
    else if ((*(byte *)(DAT_08022a90 + 0xb) & 7) >> 2 != 0) {
      bVar1 = *(byte *)(DAT_080226ec + 0x124);
      *(byte *)(DAT_080226ec + 0x124) = bVar1 + 1;
      iVar4 = DAT_08022b60;
      if ((*(byte *)(DAT_08022b60 + 0x3d) + 5) * 2 < (uint)bVar1) {
        *(undefined1 *)(iVar2 + 0x124) = 0;
        *(byte *)(iVar3 + 0xb) = *(byte *)(iVar3 + 0xb) & 0xfb;
        recovery_fn(*(undefined1 *)(iVar4 + 0x43));
      }
    }
  }
  else {
    bVar1 = *(byte *)(DAT_080226ec + 0x124);
    *(byte *)(DAT_080226ec + 0x124) = bVar1 + 1;
    iVar3 = DAT_08022b60;
    if ((*(byte *)(DAT_08022b60 + 0x3c) + 5) * 2 < (uint)bVar1) {
      *(undefined1 *)(iVar2 + 0x124) = 0;
      recovery_fn(*(undefined1 *)(iVar3 + 0x43));
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080225dc (GhidraScript)
undefined4 recovery_fn(void)

{
  int iVar1;
  uint uVar2;
  undefined4 uVar3;
  undefined4 in_r3;
  byte bVar4;
  undefined8 uVar5;
  
  if (((((*(byte *)(DAT_08022a90 + 2) & 7) >> 2 == 0) && (*DAT_08022a94 == '\0')) &&
      (*DAT_08023060 != 'g')) &&
     (((*DAT_08023060 != 'h' && (*DAT_08023060 != 'i')) && (*DAT_08023060 != 'j')))) {
    uVar2 = FUN_080296ca(7);
    FUN_0802977c(uVar2);
    if (uVar2 < 0xd65) {
      if (uVar2 < 0xd1d) {
        if (uVar2 < 0xc53) {
          if (uVar2 < 0xb23) {
            bVar4 = 0;
          }
          else {
            bVar4 = 1;
          }
        }
        else {
          bVar4 = 2;
        }
      }
      else {
        bVar4 = 3;
      }
    }
    else {
      bVar4 = 4;
    }
    uVar5 = FUN_0802815c();
    uVar5 = FUN_08029798((int)uVar5,(int)((ulonglong)uVar5 >> 0x20),0x66666666,DAT_08023064);
    FUN_0802910c((int)uVar5,(int)((ulonglong)uVar5 >> 0x20),0,DAT_08023068);
    FUN_08029354();
    uVar5 = FUN_0802815c();
    uVar5 = FUN_08029798((int)uVar5,(int)((ulonglong)uVar5 >> 0x20),0x33333333,DAT_0802306c);
    FUN_0802910c((int)uVar5,(int)((ulonglong)uVar5 >> 0x20),0,DAT_08023070);
    uVar3 = FUN_08029354();
    iVar1 = DAT_080226ec;
    uVar5 = FUN_0802815c(uVar3);
    FUN_0802993c((int)uVar5,(int)((ulonglong)uVar5 >> 0x20),DAT_08023074,DAT_08023078);
    uVar3 = FUN_08029354();
    *(undefined4 *)(iVar1 + 0x137) = uVar3;
    if (bVar4 != *(byte *)(iVar1 + 0x36)) {
      if (*(byte *)(iVar1 + 0x36) < bVar4) {
        if (*(int *)(iVar1 + 0x37) + 0x1eU < uVar2) {
          *(byte *)(iVar1 + 0x36) = bVar4;
          FUN_0801fcd0(bVar4);
        }
      }
      else {
        *(uint *)(iVar1 + 0x37) = uVar2;
        *(byte *)(iVar1 + 0x36) = bVar4;
        FUN_0801fcd0(bVar4);
      }
    }
  }
  return in_r3;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08022854 (GhidraScript)
void recovery_fn(char param_1,undefined4 param_2)

{
  undefined1 auStack_18 [4];
  undefined1 auStack_14 [3];
  undefined1 auStack_11 [5];
  
  if (*DAT_08023060 == '\0') {
    FUN_0801a84c(param_2,auStack_18);
    if (*(char *)(DAT_08022b60 + 0xc) == '\x01') {
      if (param_1 == '\0') {
        recovery_fn(0x1d,0x16,auStack_18,4,7,6);
        FUN_0801cd32(0x1d,0x6a,0x12,0x14);
        recovery_fn(0x23,0x6c,auStack_11,4,2,3);
      }
      else {
        recovery_fn(0x4c,0x16,auStack_18,4,7,6);
        FUN_0801cd32(0x4c,0x6a,0x12,0x14);
        recovery_fn(0x52,0x6c,auStack_11,4,2,3);
      }
    }
    else {
      recovery_fn(0x32,0xe,auStack_18,4,4,9);
      recovery_fn(0x32,0x46,auStack_14,4,3,9);
      recovery_fn(0x40,0x78,auStack_11,4,2,4);
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08023084 (GhidraScript)
undefined8 recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  undefined4 uVar1;
  undefined4 uStack_20;
  byte bStack_1c;
  byte bStack_1b;
  undefined1 uStack_1a;
  undefined1 uStack_19;
  
  bStack_1c = (byte)param_4;
  bStack_1b = (byte)((uint)param_4 >> 8);
  uStack_1a = (undefined1)((uint)param_4 >> 0x10);
  uStack_19 = (undefined1)((uint)param_4 >> 0x18);
  uStack_20 = param_3;
  FUN_0801a5c0(param_1,6);
  FUN_0801d8c0(&uStack_20,param_1,6);
  if (bStack_1c == 0) {
    if (bStack_1b < 5) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (5 < bStack_1b) {
      bStack_1b = 6;
      uStack_1a = 2;
      uStack_19 = 5;
    }
  }
  else if (bStack_1c == 2) {
    if (bStack_1b < 5) {
      bStack_1b = 0;
    }
    else {
      bStack_1b = 5;
    }
    uStack_19 = 0;
    uStack_1a = 0;
  }
  else if (bStack_1c < 2) {
    if (bStack_1b == 0) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (bStack_1b < 2) {
      bStack_1b = 1;
      uStack_1a = 0;
      uStack_19 = 0;
    }
    else if (bStack_1b < 5) {
      bStack_1b = 2;
      uStack_1a = 5;
      uStack_19 = 0;
    }
    else if (bStack_1b < 8) {
      bStack_1b = 5;
      uStack_1a = 0;
      uStack_19 = 0;
    }
    else if (bStack_1b < 10) {
      bStack_1b = 8;
      uStack_1a = 7;
      uStack_19 = 5;
    }
  }
  else if (bStack_1c == 4) {
    if (bStack_1b < 3) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (bStack_1b < 5) {
      bStack_1b = 3;
      uStack_1a = 7;
      uStack_19 = 5;
    }
    else {
      bStack_1b = 5;
      uStack_1a = 0;
      uStack_19 = 0;
    }
  }
  else if (bStack_1c < 4) {
    if (bStack_1b == 0) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (bStack_1b < 5) {
      bStack_1b = 1;
      uStack_1a = 2;
      uStack_19 = 5;
    }
    else if (bStack_1b < 7) {
      bStack_1b = 5;
      uStack_1a = 0;
      uStack_19 = 0;
    }
    else if (bStack_1b < 10) {
      bStack_1b = 7;
      uStack_1a = 5;
      uStack_19 = 0;
    }
  }
  else if (bStack_1c == 6) {
    if (bStack_1b < 2) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (bStack_1b < 5) {
      bStack_1b = 2;
      uStack_1a = 5;
      uStack_19 = 0;
    }
    else if (bStack_1b < 8) {
      bStack_1b = 5;
      uStack_1a = 0;
      uStack_19 = 0;
    }
    else {
      bStack_1b = 8;
      uStack_1a = 7;
      uStack_19 = 5;
    }
  }
  else if (bStack_1c < 6) {
    if (bStack_1b < 5) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (bStack_1b < 6) {
      bStack_1b = 5;
      uStack_1a = 0;
      uStack_19 = 0;
    }
    else {
      bStack_1b = 6;
      uStack_1a = 2;
      uStack_19 = 5;
    }
  }
  else if (bStack_1c == 8) {
    if (bStack_1b == 0) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (bStack_1b < 5) {
      bStack_1b = 1;
      uStack_1a = 2;
      uStack_19 = 5;
    }
    else if (bStack_1b < 7) {
      bStack_1b = 5;
      uStack_1a = 0;
      uStack_19 = 0;
    }
    else {
      bStack_1b = 7;
      uStack_1a = 5;
      uStack_19 = 0;
    }
  }
  else if (bStack_1c < 8) {
    if (bStack_1b < 5) {
      bStack_1b = 0;
    }
    else {
      bStack_1b = 5;
    }
    uStack_19 = 0;
    uStack_1a = 0;
  }
  else if (bStack_1c == 9) {
    if (bStack_1b < 3) {
      uStack_19 = 0;
      uStack_1a = 0;
      bStack_1b = 0;
    }
    else if (bStack_1b < 5) {
      bStack_1b = 3;
      uStack_1a = 7;
      uStack_19 = 5;
    }
    else {
      bStack_1b = 5;
      uStack_1a = 0;
      uStack_19 = 0;
    }
  }
  FUN_0801a5fc(&uStack_20,8);
  uVar1 = FUN_0801a426(&uStack_20,8);
  FUN_0801a8da(uVar1,param_2);
  return CONCAT17(uStack_19,CONCAT16(uStack_1a,CONCAT15(bStack_1b,CONCAT14(bStack_1c,uStack_20))));
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08023408 (GhidraScript)
undefined4 recovery_fn(byte param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  undefined1 *puVar1;
  
  *DAT_08023584 = 0;
  *DAT_08023588 = 0;
  puVar1 = DAT_0802356c;
  if (param_1 < 10) {
    FUN_080260a4(*DAT_0802356c,param_1);
  }
  else if (param_1 < 100) {
    FUN_080260a4(*DAT_0802356c,param_1 / 10);
    FUN_0801baa4(0x1e);
    FUN_080260a4(*puVar1,(uint)param_1 % 10);
    FUN_0801baa4(10);
  }
  else if (param_1 < 0x81) {
    FUN_080260a4(*DAT_0802356c,param_1 / 100);
    FUN_080260a4(*puVar1,((uint)param_1 % 100) / 10);
    FUN_080260a4(*puVar1,(uint)param_1 % 10);
  }
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08023798 (GhidraScript)
void recovery_fn(uint param_1,char param_2)

{
  uint *puVar1;
  uint uVar2;
  
  puVar1 = DAT_0802380c;
  uVar2 = *DAT_0802380c;
  if ((param_1 & 0x300000) == 0x300000) {
    uVar2 = uVar2 & 0xf0ffffff;
    *DAT_0802380c = *DAT_0802380c & 0xf0ffffff;
  }
  else if ((int)(param_1 << 0xb) < 0) {
    uVar2 = uVar2 & ~(3 << ((param_1 & 0xfffff) >> 0x10)) | 0xf000000;
  }
  else {
    uVar2 = uVar2 & ~((param_1 & 0xffff) << ((param_1 >> 0x15 & 0xf) << 4)) | 0xf000000;
  }
  if (param_2 != '\0') {
    uVar2 = uVar2 | (param_1 & 0xffff) << ((param_1 >> 0x15 & 0xf) << 4);
  }
  *puVar1 = uVar2;
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08023eaa (GhidraScript)
undefined4 recovery_fn(int param_1,uint param_2,undefined4 param_3,undefined4 param_4)

{
  undefined4 uVar1;
  int iVar2;
  uint uVar3;
  
  for (uVar3 = 0; uVar3 < param_2; uVar3 = uVar3 + 1) {
    do {
      uVar1 = DAT_08023ed4;
      iVar2 = FUN_0802ada4(DAT_08023ed4,0x40);
    } while (iVar2 == 0);
    FUN_0802ad94(uVar1,*(undefined1 *)(param_1 + uVar3));
  }
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08023fb0 (GhidraScript)
undefined8 recovery_fn(byte param_1,byte param_2,byte param_3,uint param_4)

{
  undefined4 uVar1;
  uint uVar2;
  
  if (*DAT_08024034 == '\0') {
    uVar2 = ((uint)param_3 + (uint)param_1 * 0xe10 + (uint)param_2 * 0x3c) * 1000 +
            ((param_4 & 0xffff) * 1000) / 1000;
    FUN_08023f4c(uVar2 & 0xffff);
    for (uVar2 = uVar2 >> 0x10; (uVar2 & 0xffff) != 0; uVar2 = uVar2 - 1) {
      FUN_08023f4c(0x8000);
      FUN_08023f4c(0x8000);
    }
    uVar1 = 0;
  }
  else {
    uVar1 = 0x55;
  }
  return CONCAT44(param_4,uVar1);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080240e8 (GhidraScript)
undefined4 recovery_fn(void)

{
  int iVar1;
  undefined4 unaff_r7;
  
  iVar1 = FUN_0802375e(DAT_08024cf4,0x40);
  if (iVar1 == 0) {
    *(byte *)(DAT_08024e1c + 0xb) = *(byte *)(DAT_08024e1c + 0xb) & 0xdf;
  }
  return unaff_r7;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08024106 (GhidraScript)
undefined8 recovery_fn(void)

{
  int iVar1;
  int iVar2;
  undefined4 uVar3;
  undefined4 in_r3;
  
  uVar3 = DAT_08024c20;
  iVar2 = FUN_0802375e(DAT_08024c20,0x400);
  iVar1 = DAT_08024e1c;
  if ((iVar2 == 0) ||
     ((((*(byte *)(DAT_08024e1c + 0xb) & 0x3f) >> 5 != 0 && (*(char *)(DAT_08024d64 + 0x2c) != '\0')
       ) || (*DAT_08024d68 != '\0')))) {
    if ((*(char *)(DAT_08024d64 + 0x2f) == '\0') || (*(char *)(DAT_08024d64 + 0x1e) != '\x02')) {
      if ((*(byte *)(DAT_08024e1c + 8) & 0xc) == 0) {
        if ((*(byte *)(DAT_08024e1c + 0xb) & 0x3f) >> 5 == 0) {
          FUN_080247cc();
        }
        else {
          FUN_0802445e();
        }
        uVar3 = 1;
      }
      else {
        FUN_080242b8();
        *(byte *)(iVar1 + 8) = *(byte *)(iVar1 + 8) & 0xfb;
        *(byte *)(iVar1 + 8) = *(byte *)(iVar1 + 8) & 0xf7;
        FUN_08023788(uVar3,2);
        uVar3 = 0xff;
      }
    }
    else {
      FUN_08020da6();
      uVar3 = 0xff;
    }
  }
  else {
    *DAT_08024e20 = 0;
    if ((*(byte *)(iVar1 + 8) & 0xc) == 0) {
      FUN_08024606();
      FUN_08024a1a();
    }
    uVar3 = 2;
  }
  return CONCAT44(in_r3,uVar3);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080242b8 (GhidraScript)
uint recovery_fn(void)

{
  int iVar1;
  byte *pbVar2;
  int iVar3;
  int iVar4;
  undefined1 *puVar5;
  char cVar6;
  uint in_r3;
  uint uStack_20;
  
  iVar3 = DAT_08024e24;
  iVar1 = DAT_08024d64;
  cVar6 = FUN_0801f28e(*(undefined1 *)
                        ((uint)*(byte *)(DAT_08024d64 + 0x40) * 0x1e + DAT_08024e24 + 3));
  FUN_080229c6();
  iVar4 = DAT_08024e28;
  *(undefined2 *)(DAT_08024e28 + 0x103) = 0;
  pbVar2 = DAT_08024e1c;
  uStack_20 = in_r3;
  if ((DAT_08024e1c[8] & 0xc) != 0) {
    DAT_08024e1c[2] = DAT_08024e1c[2] & 0xfb;
    pbVar2[2] = pbVar2[2] & 0xcf;
    pbVar2[4] = pbVar2[4] & 0xdf;
    *(undefined2 *)(iVar4 + 0x84) = 0;
    if ((pbVar2[7] & 3) >> 1 == 0) {
      uStack_20 = (*(byte *)((uint)*(byte *)(iVar1 + 0x40) * 0x1e + iVar3 + 0xc) & 3) >> 1;
      FUN_0802760c(cVar6,0,*(undefined1 *)((uint)*(byte *)(iVar1 + 0x40) * 0x1e + iVar3 + 0x11),0);
      FUN_08024d18(0);
      FUN_08024d3c(0);
      FUN_08024d08(0);
      if ((*pbVar2 & 0x7f) >> 6 != 0) {
        FUN_08019910(0xd);
      }
      FUN_080272a4(cVar6,0);
      if (*(char *)(iVar1 + 4) == '\0') {
        FUN_08023788(DAT_08024cf4,0x400);
      }
      else {
        FUN_08023780(DAT_08024cf4,0x400);
      }
      puVar5 = DAT_08024e34;
      *DAT_08024e34 = 0x57;
      *(undefined2 *)(puVar5 + 2) = 0xc00;
      FUN_0802689a(cVar6,puVar5);
      *puVar5 = 0x79;
      *(undefined2 *)(puVar5 + 2) = 0x9932;
      FUN_0802689a(cVar6,puVar5);
      *puVar5 = 0x3a;
      *(undefined2 *)(puVar5 + 2) = 0x40e3;
      FUN_0802689a(cVar6,puVar5);
      FUN_08024d6c(cVar6,0);
      if ((cVar6 == '\x01') &&
         ((*(byte *)(iVar3 + (uint)*(byte *)(iVar1 + 0x40) * 0x1e + 0xc) & 1) == 0)) {
        *puVar5 = 10;
        *(undefined2 *)(puVar5 + 2) = *(undefined2 *)(iVar4 + 0x122);
        FUN_0802689a(1,puVar5);
      }
      if (*DAT_08024e38 == '\0') {
        recovery_fn(0xff);
      }
      FUN_08022a98();
      FUN_0801e240(*(undefined1 *)(iVar1 + 0x40));
    }
    else {
      pbVar2[7] = pbVar2[7] & 0xfd;
    }
  }
  return uStack_20;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080247cc (GhidraScript)
void recovery_fn(void)

{
  ushort uVar1;
  undefined4 uVar2;
  int iVar3;
  byte *pbVar4;
  int iVar5;
  int iVar6;
  char cVar7;
  undefined4 uStack_3c;
  undefined4 uStack_38;
  undefined4 uStack_34;
  
  iVar6 = DAT_08024e28;
  *(undefined1 *)(DAT_08024e28 + 1) = 0;
  *(undefined2 *)(iVar6 + 0x103) = 0;
  pbVar4 = DAT_08024e1c;
  if ((*(char *)(iVar6 + 0x114) != '\0') || (cVar7 = '\x01', (DAT_08024e1c[0xb] & 0x1f) >> 4 != 0))
  {
    FUN_08020da6();
    return;
  }
  FUN_08029ab8(*(undefined4 *)(iVar6 + 0x137),DAT_08024e3c);
  if (cVar7 == '\0') {
    *(undefined2 *)(iVar6 + 0x13c) = 0x20;
    uVar1 = *(ushort *)(iVar6 + 0x13c);
    *(ushort *)(iVar6 + 0x13c) = uVar1 + 1;
    if (0x1e < uVar1) {
      *(undefined2 *)(iVar6 + 0x13c) = 0;
      *(undefined1 *)(iVar6 + 0x114) = 6;
      FUN_080260a4(*DAT_08024e40,0x24);
      return;
    }
  }
  iVar5 = DAT_08024e24;
  iVar3 = DAT_08024d64;
  cVar7 = FUN_0801f28e(*(undefined1 *)
                        ((uint)*(byte *)(DAT_08024d64 + 0x40) * 0x1e + DAT_08024e24 + 3));
  FUN_080229c6();
  *(undefined2 *)(iVar6 + 0xdf) = 10;
  if ((*pbVar4 & 0x7f) >> 6 != 0) {
    FUN_08019910(0x10);
    FUN_08023788(DAT_08024c20,2);
    return;
  }
  if ((*(byte *)((uint)*(byte *)(iVar3 + 0x40) * 0x1e + iVar5 + 0xd) & 7) >> 2 != 0) {
    if (cVar7 == '\x01') {
      if (*DAT_08024e2c != '\0') {
        FUN_08020da6();
        if (*DAT_08024e38 != '\0') {
          pbVar4[7] = pbVar4[7] | 2;
          recovery_fn(0);
        }
        FUN_0801baa4(1000);
        return;
      }
    }
    else if (*DAT_08024e30 != '\0') {
      FUN_08020da6();
      if (*DAT_08024e38 != '\0') {
        pbVar4[7] = pbVar4[7] | 2;
        recovery_fn(0);
      }
      FUN_0801baa4(1000);
      return;
    }
  }
  if ((pbVar4[2] & 7) >> 2 != 0) {
    return;
  }
  pbVar4[2] = pbVar4[2] | 4;
  pbVar4[2] = pbVar4[2] & 0xcf | (*(char *)(iVar3 + 0x40) + 1U & 3) << 4;
  *(undefined1 *)(iVar6 + 0x128) = 3;
  uVar2 = DAT_08024c20;
  if ((((*DAT_08024e38 != '\0') && (*DAT_08024e38 != 'g')) && (*DAT_08024e38 != 'h')) &&
     ((*DAT_08024e38 != 'i' && (*DAT_08024e38 != 'j')))) {
    pbVar4[7] = pbVar4[7] | 2;
    recovery_fn(0);
    return;
  }
  FUN_08023788(DAT_08024c20,2);
  recovery_fn(*(undefined1 *)(iVar3 + 0x40),cVar7,0);
  if (cVar7 == '\x01') {
    *DAT_08024e2c = '\0';
  }
  else {
    *DAT_08024e30 = '\0';
  }
  if ((pbVar4[2] & 3) >> 1 == 0) {
    FUN_08024d18(1);
    FUN_08024d3c(0);
    FUN_0801e240('\x01' - *(char *)(iVar3 + 0x40));
    FUN_080272e2('\x01' - cVar7,0);
    FUN_08023788(uVar2,2);
  }
  else {
    FUN_08024d18(1);
    FUN_08024d3c(0);
  }
  FUN_0801d8c0(&uStack_3c,iVar5 + (uint)*(byte *)(iVar3 + 0x40) * 0x1e,0x1e);
  iVar6 = FUN_0801acfc(*(undefined1 *)(iVar3 + 0x40),uStack_3c,uStack_38,uStack_34);
  if (iVar6 != 0) {
    FUN_08024a1a();
    return;
  }
  recovery_fn(*(undefined1 *)(iVar3 + 0x40));
  FUN_08027964(*(undefined1 *)(iVar3 + 0x40),cVar7);
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08024a1a (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  byte *pbVar2;
  int iVar3;
  int iVar4;
  undefined1 *puVar5;
  char cVar6;
  undefined4 uStack_3c;
  undefined4 uStack_38;
  undefined4 uStack_34;
  uint uStack_30;
  
  pbVar2 = DAT_08024e1c;
  if ((-1 < (char)DAT_08024e1c[2]) &&
     (FUN_08020fa4(0), iVar3 = DAT_08024e24, iVar1 = DAT_08024d64, (pbVar2[2] & 7) >> 2 != 0)) {
    cVar6 = FUN_0801f28e(*(undefined1 *)
                          ((uint)*(byte *)(DAT_08024d64 + 0x40) * 0x1e + DAT_08024e24 + 3));
    FUN_08027bc6(*(undefined1 *)(iVar1 + 0x40),cVar6);
    pbVar2[2] = pbVar2[2] & 0xcf;
    pbVar2[4] = pbVar2[4] & 0xdf;
    iVar4 = DAT_08024e28;
    *(undefined2 *)(DAT_08024e28 + 0x84) = 0;
    if ((pbVar2[7] & 3) >> 1 == 0) {
      uStack_30 = (*(byte *)((uint)*(byte *)(iVar1 + 0x40) * 0x1e + iVar3 + 0xc) & 3) >> 1;
      FUN_0802760c(cVar6,0,*(undefined1 *)((uint)*(byte *)(iVar1 + 0x40) * 0x1e + iVar3 + 0x11),0);
      FUN_08024d18(0);
      FUN_08024d08(0);
      if ((*pbVar2 & 0x7f) >> 6 != 0) {
        FUN_08019910(0xd);
      }
      FUN_080272a4(cVar6,0);
      if (*(char *)(iVar1 + 4) == '\0') {
        FUN_08023788(DAT_08024cf4,0x400);
      }
      else {
        FUN_08023780(DAT_08024cf4,0x400);
      }
      FUN_08024d6c(cVar6,0);
      puVar5 = DAT_08024e34;
      if ((cVar6 == '\x01') &&
         ((*(byte *)((uint)*(byte *)(iVar1 + 0x40) * 0x1e + iVar3 + 0xc) & 1) == 0)) {
        *DAT_08024e34 = 10;
        *(undefined2 *)(puVar5 + 2) = *(undefined2 *)(iVar4 + 0x122);
        FUN_0802689a(1);
      }
      if ((((*DAT_08024e38 != 'g') && (*DAT_08024e38 != 'h')) && (*DAT_08024e38 != 'i')) &&
         (*DAT_08024e38 != 'j')) {
        recovery_fn(0xff);
      }
      FUN_08022a24();
      if (((pbVar2[2] & 3) >> 1 == 0) || (*(char *)(iVar1 + 0xc) != '\x01')) {
        FUN_0801d8c0(&uStack_3c,iVar3 + (uint)*(byte *)(iVar1 + 0x40) * 0x1e,0x1e);
        FUN_0801ab36(*(undefined1 *)(iVar1 + 0x40),uStack_3c,uStack_38,uStack_34);
        pbVar2[1] = pbVar2[1] & 0xef | (*(byte *)(iVar1 + 0x40) & 1) << 4;
        pbVar2[1] = pbVar2[1] & 0xdf | (*(byte *)(iVar1 + 0x40) & 1) << 5;
      }
      else {
        FUN_0801d8c0(&uStack_3c,iVar3 + (uint)*(byte *)(iVar1 + 0x40) * 0x1e,0x1e);
        FUN_0801ab36(*(undefined1 *)(iVar1 + 0x40),uStack_3c,uStack_38,uStack_34);
        pbVar2[1] = pbVar2[1] & 0xef | (*(byte *)(iVar1 + 0x40) & 1) << 4;
        pbVar2[1] = pbVar2[1] & 0xdf | (*(byte *)(iVar1 + 0x40) & 1) << 5;
      }
      FUN_0801e240(*(undefined1 *)(iVar1 + 0x40));
      recovery_fn(*(undefined1 *)(iVar1 + 0x40),cVar6,0);
      if (*(char *)(DAT_08024e44 + 0x17) == '\x01') {
        recovery_fn(3);
      }
      FUN_0801baa4(0x32);
      pbVar2[2] = pbVar2[2] & 0xfb;
    }
    else {
      pbVar2[7] = pbVar2[7] & 0xfd;
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080252ac (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  int iVar2;
  byte *pbVar3;
  int iVar4;
  undefined1 uVar5;
  int iVar6;
  undefined4 uStack_3c;
  undefined4 uStack_38;
  undefined4 uStack_34;
  
  iVar4 = DAT_08025d04;
  iVar2 = DAT_08025a48;
  uVar5 = FUN_0801f28e(*(undefined1 *)
                        ((uint)*(byte *)(DAT_08025d04 + 0x40) * 0x1e + DAT_08025a48 + 3));
  iVar1 = DAT_08025a40;
  if ((-1 < (int)((uint)*(byte *)(DAT_08025a40 + 2) << 0x1d)) &&
     (-1 < (int)((uint)*(byte *)(DAT_08025a40 + 3) << 0x1a))) {
    iVar6 = FUN_0801f28e(*(undefined1 *)((uint)*(byte *)(iVar4 + 0x40) * 0x1e + iVar2 + 3));
    if (iVar6 == 0) {
      if ((*(char *)(DAT_08025a44 + 0x10d) != '\0') && (*(char *)(DAT_08025a44 + 0x10e) != '\0')) {
        *DAT_08025ac4 = 0;
      }
      FUN_08025080();
    }
    else {
      if ((*(char *)(DAT_08025a44 + 0x10d) != '\0') && (*(char *)(DAT_08025a44 + 0x10e) != '\0')) {
        *DAT_08025ac8 = 0;
      }
      FUN_08024f56();
    }
  }
  pbVar3 = DAT_08025ac8;
  if ((*(byte *)(iVar1 + 2) & 7) >> 2 == 0) {
    if ((*(byte *)(iVar1 + 2) & 1) != *DAT_08025ac8) {
      *(byte *)(iVar1 + 2) = *(byte *)(iVar1 + 2) & 0xfe | *DAT_08025ac8 & 1;
      if (*pbVar3 == 0) {
        FUN_0801e240(*(undefined1 *)(iVar4 + 0x40));
      }
      else {
        recovery_fn(*(undefined1 *)(iVar4 + 0x40));
      }
    }
    pbVar3 = DAT_08025ac4;
    if (*(byte *)(iVar1 + 1) >> 7 != *DAT_08025ac4) {
      *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0x7f | *DAT_08025ac4 << 7;
      if (*pbVar3 == 0) {
        FUN_0801e240(*(undefined1 *)(iVar4 + 0x40));
      }
      else {
        recovery_fn(*(undefined1 *)(iVar4 + 0x40));
      }
    }
  }
  iVar6 = DAT_08025a44;
  if (*(char *)(iVar4 + 1) != '\0') {
    if (*(short *)(DAT_08025a44 + 0xdf) == 0) {
      if ((((*DAT_08025ac4 == 0 && *DAT_08025ac8 == 0) &&
           (-1 < (int)((uint)*(byte *)(iVar1 + 2) << 0x1d))) &&
          (-1 < (int)((uint)*(byte *)(iVar1 + 6) << 0x1a))) &&
         (((*DAT_08025f00 == '\0' && ((*(byte *)(iVar1 + 8) & 0xc) == 0)) &&
          (((*(byte *)(iVar1 + 7) & 1) == 0 && (*DAT_08025f7c == '\0')))))) {
        *(short *)(DAT_08025a44 + 0x86) = *(short *)(DAT_08025a44 + 0x86) + 1;
        if (*(short *)(iVar6 + 0x86) == 0x14) {
          FUN_08025e74(*(undefined1 *)(iVar4 + 0x40),1);
          FUN_08025e74(*(undefined1 *)(iVar4 + 0x40),0);
          *(byte *)(iVar1 + 3) = *(byte *)(iVar1 + 3) | 0x20;
        }
        else if (0x27 < *(ushort *)(iVar6 + 0x86)) {
          FUN_08025f04(*(undefined1 *)(iVar4 + 0x40),uVar5);
          FUN_0801d8c0(&uStack_3c,iVar2 + (uint)*(byte *)(iVar4 + 0x40) * 0x1e,0x1e);
          FUN_0801ab36(*(undefined1 *)(iVar4 + 0x40),uStack_3c,uStack_38,uStack_34);
          *(undefined2 *)(iVar6 + 0x86) = 0;
          *(byte *)(iVar1 + 3) = *(byte *)(iVar1 + 3) & 0xdf;
        }
      }
    }
    else {
      *(short *)(DAT_08025a44 + 0xdf) = *(short *)(DAT_08025a44 + 0xdf) + -1;
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08025496 (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  byte *pbVar2;
  int iVar3;
  int iVar4;
  undefined4 in_r3;
  undefined4 uStack_34;
  undefined4 uStack_30;
  undefined4 uStack_2c;
  undefined4 uStack_14;
  
  iVar3 = DAT_08025d04;
  uStack_14 = in_r3;
  if (*(char *)(DAT_08025d04 + 1) == '\0') {
    FUN_0802519e();
  }
  else if (*(ushort *)(DAT_08025a44 + 0x86) < 0x3c) {
    FUN_0802519e();
  }
  pbVar2 = DAT_08025ac8;
  iVar1 = DAT_08025a40;
  if ((*(byte *)(DAT_08025a40 + 2) & 6) != 4) {
    if ((*(byte *)(DAT_08025a40 + 2) & 1) != *DAT_08025ac8) {
      *(byte *)(DAT_08025a40 + 2) = *(byte *)(DAT_08025a40 + 2) & 0xfe | *DAT_08025ac8 & 1;
      if (*pbVar2 != 0) {
        if ((*(byte *)(iVar1 + 8) & 0xc) != 0) {
          recovery_fn();
          *(byte *)(iVar1 + 8) = *(byte *)(iVar1 + 8) & 0xfb;
          *(byte *)(iVar1 + 8) = *(byte *)(iVar1 + 8) & 0xf7;
          *(undefined1 *)(DAT_08025a44 + 0xd6) = 0;
          FUN_08024d3c(0);
          FUN_08024d18(0);
          FUN_08023788(DAT_080258f0,2);
          return;
        }
        if ((*(byte *)(iVar1 + 2) & 3) >> 1 == 0) {
          if ((*(byte *)(iVar1 + 1) & 0x1f) >> 4 == 0) {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0xdf;
          }
          else {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) | 0x20;
          }
        }
        else {
          iVar4 = FUN_0801f28e(*(undefined1 *)(DAT_08025a48 + 3));
          if (iVar4 == 0) {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0xef;
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0xdf;
          }
          else {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) | 0x10;
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) | 0x20;
          }
        }
      }
      FUN_0801dc4e();
    }
    pbVar2 = DAT_08025ac4;
    if (*(byte *)(iVar1 + 1) >> 7 != *DAT_08025ac4) {
      *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0x7f | *DAT_08025ac4 << 7;
      if (*pbVar2 != 0) {
        if ((*(byte *)(iVar1 + 8) & 0xc) != 0) {
          recovery_fn();
          *(byte *)(iVar1 + 8) = *(byte *)(iVar1 + 8) & 0xfb;
          *(byte *)(iVar1 + 8) = *(byte *)(iVar1 + 8) & 0xf7;
          *(undefined1 *)(DAT_08025a44 + 0xd6) = 0;
          FUN_08024d3c(0);
          FUN_08024d18(0);
          FUN_08023788(DAT_080258f0,2);
          return;
        }
        if ((*(byte *)(iVar1 + 2) & 3) >> 1 == 0) {
          if ((*(byte *)(iVar1 + 1) & 0x1f) >> 4 == 0) {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0xdf;
          }
          else {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) | 0x20;
          }
        }
        else {
          iVar4 = FUN_0801f28e(*(undefined1 *)(DAT_08025a48 + 3));
          if (iVar4 == 1) {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0xef;
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0xdf;
          }
          else {
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) | 0x10;
            *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) | 0x20;
          }
        }
      }
      FUN_0801dc4e();
    }
  }
  iVar4 = DAT_08025a44;
  if ((((*(short *)(DAT_08025a44 + 0x7c) == 0x14) &&
       (*(undefined2 *)(DAT_08025a44 + 0x7c) = 0, *DAT_08025ac4 == 0 && *DAT_08025ac8 == 0)) &&
      (-1 < (int)((uint)*(byte *)(iVar1 + 2) << 0x1d))) &&
     (((-1 < (int)((uint)*(byte *)(iVar1 + 6) << 0x1a) && (*DAT_08025f00 == '\0')) &&
      (((*(byte *)(iVar1 + 8) & 0xc) == 0 &&
       (((*(byte *)(iVar1 + 7) & 1) == 0 && (*DAT_08025f7c == '\0')))))))) {
    if ((*(byte *)(iVar1 + 3) & 0x3f) >> 5 == 0) {
      if (*(char *)(iVar4 + 0x128) != '\0') {
        *(char *)(iVar4 + 0x128) = *(char *)(iVar4 + 0x128) + -1;
      }
      if ((*(byte *)(iVar1 + 1) & 0x1f) >> 4 == 0) {
        if (((*(char *)(iVar3 + 1) != '\0') || ((*(byte *)(iVar1 + 2) & 3) >> 1 == 0)) ||
           (*(char *)(iVar4 + 0x128) != '\0')) {
          FUN_0801d8c0(&uStack_34,DAT_08025f80,0x1e);
          FUN_0801ab36(1,uStack_34,uStack_30,uStack_2c);
        }
        *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) | 0x10;
        if (*(short *)(iVar4 + 0xdf) == 0) {
          if (*(char *)(iVar3 + 1) != '\0') {
            *(byte *)(iVar1 + 3) = *(byte *)(iVar1 + 3) | 0x20;
          }
        }
        else {
          *(short *)(iVar4 + 0xdf) = *(short *)(iVar4 + 0xdf) + -1;
        }
      }
      else {
        if (((*(char *)(iVar3 + 1) != '\0') || ((*(byte *)(iVar1 + 2) & 3) >> 1 == 0)) ||
           (*(char *)(iVar4 + 0x128) != '\0')) {
          FUN_0801d8c0(&uStack_34,DAT_08025a48,0x1e);
          FUN_0801ab36(0,uStack_34,uStack_30,uStack_2c);
        }
        *(byte *)(iVar1 + 1) = *(byte *)(iVar1 + 1) & 0xef;
      }
    }
    else if (*(char *)(iVar3 + 1) == '\0') {
      *(byte *)(iVar1 + 3) = *(byte *)(iVar1 + 3) & 0xdf;
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08025780 (GhidraScript)
void recovery_fn(undefined4 param_1,undefined1 param_2,char param_3)

{
  if (param_3 == '\x01') {
    FUN_0802732e(param_2,1);
  }
  else {
    FUN_0802732e(param_2,0);
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080257a8 (GhidraScript)
undefined4 recovery_fn(void)

{
  byte bVar1;
  int iVar2;
  int iVar3;
  int iVar4;
  undefined4 in_r3;
  undefined1 unaff_r4;
  uint uVar5;
  
  iVar2 = DAT_08025a40;
  if (*DAT_08025ac4 == '\0') {
    *(undefined1 *)(DAT_08025a44 + 0xff) = 0;
    *DAT_08025f84 = '\0';
    recovery_fn(unaff_r4,1,0);
  }
  else {
    if ((*(byte *)(DAT_08025a40 + 2) & 3) >> 1 == 0) {
      uVar5 = (*(byte *)(DAT_08025a40 + 1) & 0x1f) >> 4;
    }
    else {
      iVar3 = FUN_0801f28e(*(undefined1 *)(DAT_08025a48 + 3));
      if (iVar3 == 1) {
        uVar5 = 0;
      }
      else {
        uVar5 = 1;
      }
    }
    if (*(char *)(DAT_08025a48 + uVar5 * 0x1e + 0x10) == '\0') {
      *(undefined1 *)(DAT_08025a44 + 0xff) = 0;
      recovery_fn(uVar5,1,1);
    }
    else if (((*(char *)(DAT_08025d04 + 0x2c) == '\0') ||
             ((uint)*(byte *)(DAT_08025d04 + 0x2c) != uVar5 + 1)) ||
            ((*(byte *)(iVar2 + 7) & 1) != 0)) {
      iVar4 = FUN_0802375e(DAT_080258f4,0x800);
      iVar3 = DAT_08025a44;
      if (iVar4 == 1) {
        bVar1 = *(byte *)(DAT_08025a44 + 0xff);
        *(byte *)(DAT_08025a44 + 0xff) = bVar1 + 1;
        if ((4 < bVar1) || ((*(byte *)(iVar2 + 7) & 1) != 0)) {
          *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) & 0xbf;
          *(undefined1 *)(iVar3 + 0x13e) = 0;
          *(undefined1 *)(iVar3 + 0xff) = 0;
          *(undefined2 *)(iVar3 + 0xfd) = 500;
          if (*DAT_08025f84 == '\0') {
            *DAT_08025f84 = '\x01';
            recovery_fn(uVar5,1,1);
          }
        }
      }
      else {
        *(undefined1 *)(DAT_08025a44 + 0xff) = 0;
        if ((*(short *)(iVar3 + 0xfd) != 0) &&
           (*(short *)(iVar3 + 0xfd) = *(short *)(iVar3 + 0xfd) + -1, *(short *)(iVar3 + 0xfd) == 0)
           ) {
          recovery_fn(uVar5,1,0);
        }
      }
    }
    else {
      recovery_fn(uVar5,1,1);
    }
  }
  return in_r3;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080258f8 (GhidraScript)
undefined4 recovery_fn(void)

{
  byte bVar1;
  int iVar2;
  int iVar3;
  int iVar4;
  undefined4 in_r3;
  undefined1 unaff_r4;
  uint uVar5;
  
  iVar2 = DAT_08025a40;
  if (*DAT_08025ac8 == '\0') {
    *(undefined1 *)(DAT_08025a44 + 0x102) = 0;
    *DAT_08025f8c = '\0';
    recovery_fn(unaff_r4,0,0);
  }
  else {
    if ((*(byte *)(DAT_08025a40 + 2) & 3) >> 1 == 0) {
      uVar5 = (*(byte *)(DAT_08025a40 + 1) & 0x1f) >> 4;
    }
    else {
      iVar3 = FUN_0801f28e(*(undefined1 *)(DAT_08025a48 + 3));
      if (iVar3 == 0) {
        uVar5 = 0;
      }
      else {
        uVar5 = 1;
      }
    }
    if (*(char *)(DAT_08025a48 + uVar5 * 0x1e + 0x10) == '\0') {
      *(undefined1 *)(DAT_08025a44 + 0x102) = 0;
      recovery_fn(uVar5,0,1);
    }
    else if (((*(char *)(DAT_08025d04 + 0x2c) == '\0') ||
             ((uint)*(byte *)(DAT_08025d04 + 0x2c) != uVar5 + 1)) ||
            ((*(byte *)(iVar2 + 7) & 1) != 0)) {
      iVar4 = FUN_0802375e(DAT_08025f88,0x100);
      iVar3 = DAT_08025a44;
      if (iVar4 == 1) {
        bVar1 = *(byte *)(DAT_08025a44 + 0x102);
        *(byte *)(DAT_08025a44 + 0x102) = bVar1 + 1;
        if ((4 < bVar1) || ((*(byte *)(iVar2 + 7) & 1) != 0)) {
          *(undefined2 *)(iVar3 + 0x100) = 500;
          *(undefined1 *)(iVar3 + 0x102) = 0;
          *(undefined1 *)(iVar3 + 0x13f) = 0;
          *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) & 0x7f;
          if (*DAT_08025f8c == '\0') {
            *DAT_08025f8c = '\x01';
            recovery_fn(uVar5,0,1);
          }
        }
      }
      else {
        *(undefined1 *)(DAT_08025a44 + 0x102) = 0;
        if ((*(short *)(iVar3 + 0x100) != 0) &&
           (*(short *)(iVar3 + 0x100) = *(short *)(iVar3 + 0x100) + -1,
           *(short *)(iVar3 + 0x100) == 0)) {
          recovery_fn(uVar5,0,0);
        }
      }
    }
    else {
      recovery_fn(uVar5,0,1);
    }
  }
  return in_r3;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08025acc (GhidraScript)
void recovery_fn(void)

{
  byte bVar1;
  int iVar2;
  int iVar3;
  int iVar4;
  uint uVar5;
  uint uVar6;
  
  iVar2 = DAT_08025f90;
  if (*(char *)(DAT_08025d04 + 0x27) != '\x01') {
    if (*DAT_08025f98 != '\0') {
      if ((*(byte *)(DAT_08025f90 + 2) & 3) >> 1 == 0) {
        uVar6 = (*(byte *)(DAT_08025f90 + 1) & 0x1f) >> 4;
      }
      else {
        iVar3 = FUN_0801f28e(*(undefined1 *)(DAT_08025f9c + 3));
        if (iVar3 == 1) {
          uVar6 = 0;
        }
        else {
          uVar6 = 1;
        }
      }
      iVar3 = DAT_08025f9c;
      if (*(char *)(uVar6 * 0x1e + DAT_08025f9c + 0x10) == '\0') {
        iVar3 = FUN_0802375e(DAT_08025f88,0x800);
        if (iVar3 == 1) {
          *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) | 0x40;
          *(undefined1 *)(DAT_08025f94 + 0x140) = 0;
          recovery_fn(uVar6,1,0);
        }
      }
      else {
        iVar4 = FUN_0802375e(DAT_08025f88,0x800);
        if ((iVar4 == 0) &&
           (uVar5 = FUN_0802692e(1,0x1c), iVar4 = DAT_08025f94, (uVar5 & 0x100) != 0)) {
          if (*(byte *)(iVar3 + uVar6 * 0x1e + 0x10) < 2) {
            *(undefined1 *)(DAT_08025f94 + 0x13e) = 0;
            *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) | 0x40;
            *DAT_08025f84 = 0;
            recovery_fn(uVar6,1,0);
          }
          else {
            bVar1 = *(byte *)(DAT_08025f94 + 0x13e);
            *(byte *)(DAT_08025f94 + 0x13e) = bVar1 + 1;
            if (8 < bVar1) {
              *(undefined1 *)(iVar4 + 0x13e) = 0;
              *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) | 0x40;
              *DAT_08025f84 = 0;
              recovery_fn(uVar6,1,0);
            }
          }
        }
      }
    }
    iVar2 = DAT_08025f90;
    if (*DAT_08025fa0 != '\0') {
      if ((*(byte *)(DAT_08025f90 + 2) & 3) >> 1 == 0) {
        uVar6 = (*(byte *)(DAT_08025f90 + 1) & 0x1f) >> 4;
      }
      else {
        iVar3 = FUN_0801f28e(*(undefined1 *)(DAT_08025f9c + 3));
        if (iVar3 == 1) {
          uVar6 = 1;
        }
        else {
          uVar6 = 0;
        }
      }
      iVar3 = DAT_08025f9c;
      if (*(char *)(uVar6 * 0x1e + DAT_08025f9c + 0x10) == '\0') {
        iVar3 = FUN_0802375e(DAT_08025f88,0x100);
        if (iVar3 == 1) {
          *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) | 0x80;
          *(undefined1 *)(DAT_08025f94 + 0x141) = 0;
          recovery_fn(uVar6,0,0);
        }
      }
      else {
        iVar4 = FUN_0802375e(DAT_08025f88,0x100);
        if ((iVar4 == 0) &&
           (uVar5 = FUN_0802692e(0,0x1c), iVar4 = DAT_08025f94, (uVar5 & 0x100) != 0)) {
          if (*(byte *)(iVar3 + uVar6 * 0x1e + 0x10) < 2) {
            *(undefined1 *)(DAT_08025f94 + 0x13f) = 0;
            *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) | 0x80;
            *DAT_08025f8c = 0;
            recovery_fn(uVar6,0,0);
          }
          else {
            bVar1 = *(byte *)(DAT_08025f94 + 0x13f);
            *(byte *)(DAT_08025f94 + 0x13f) = bVar1 + 1;
            if (8 < bVar1) {
              *(undefined1 *)(iVar4 + 0x13f) = 0;
              *(byte *)(iVar2 + 10) = *(byte *)(iVar2 + 10) | 0x80;
              *DAT_08025f8c = 0;
              recovery_fn(uVar6,0,0);
            }
          }
        }
      }
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08025d08 (GhidraScript)
void recovery_fn(void)

{
  int iVar1;
  int iVar2;
  char cVar3;
  char unaff_r4;
  
  iVar2 = DAT_08025f94;
  iVar1 = DAT_08025f90;
  if ((*(byte *)(DAT_08025f90 + 2) & 7) >> 2 == 0) {
    if ((*(char *)(DAT_08025f94 + 0x10d) == '\0') || (*(char *)(DAT_08025f94 + 0x10e) == '\0')) {
      *(byte *)(DAT_08025f90 + 5) = *(byte *)(DAT_08025f90 + 5) | 8;
      cVar3 = FUN_0801f28e(*(undefined1 *)(DAT_08025f9c + 3));
      if ((*(byte *)(iVar1 + 2) & 3) >> 1 == 0) {
        if (cVar3 == '\x01') {
          *DAT_08025f98 = 1;
        }
        else {
          *DAT_08025fa0 = 1;
        }
        if (*(char *)(iVar2 + 0x10d) == '\0') {
          recovery_fn(0,cVar3,1);
        }
        else if (*(char *)(iVar2 + 0x10e) == '\0') {
          recovery_fn(1,cVar3,1);
        }
      }
      else {
        *(byte *)(iVar1 + 5) = *(byte *)(iVar1 + 5) | 8;
        if ((*(char *)(iVar2 + 0x10d) == '\0') && (*(char *)(iVar2 + 0x10e) == '\0')) {
          *DAT_08025f98 = 1;
          *DAT_08025fa0 = 1;
          recovery_fn(0,cVar3,1);
          recovery_fn(1,'\x01' - cVar3,1);
        }
        else if ((*(char *)(iVar2 + 0x10d) == '\0') && (*(char *)(iVar2 + 0x10e) != '\0')) {
          if (cVar3 == '\x01') {
            *DAT_08025f98 = 1;
          }
          else {
            *DAT_08025fa0 = 1;
          }
          recovery_fn(0,cVar3,1);
        }
        else if ((*(char *)(iVar2 + 0x10d) != '\0') && (*(char *)(iVar2 + 0x10e) == '\0')) {
          if (cVar3 == '\x01') {
            *DAT_08025fa0 = 1;
          }
          else {
            *DAT_08025f98 = 1;
          }
          recovery_fn(1,'\x01' - cVar3,1);
        }
      }
    }
    else if ((*(byte *)(DAT_08025f90 + 5) & 0xf) >> 3 != 0) {
      *(byte *)(DAT_08025f90 + 5) = *(byte *)(DAT_08025f90 + 5) & 0xf7;
      *DAT_08025f98 = 0;
      *DAT_08025fa0 = 0;
      recovery_fn(0,unaff_r4,0);
      recovery_fn(1,'\x01' - unaff_r4,0);
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08025e74 (GhidraScript)
undefined4 recovery_fn(byte param_1,byte param_2,undefined4 param_3,undefined4 param_4)

{
  int iVar1;
  undefined1 *puVar2;
  undefined2 uVar3;
  
  iVar1 = DAT_08025f94;
  if (*(char *)((uint)param_2 + DAT_08025f94 + 0x117) == '\0') {
    *(undefined1 *)((uint)param_2 + DAT_08025f94 + 0x117) = 1;
    puVar2 = DAT_08025fa4;
    if ((*(byte *)(DAT_08025f9c + (uint)param_1 * 0x1e + 0xc) & 3) >> 1 == 0) {
      *DAT_08025fa4 = 0x30;
      *(undefined2 *)(puVar2 + 2) = 0x7002;
      FUN_0802689a(param_2);
    }
    else {
      *DAT_08025fa4 = 0x30;
      *(undefined2 *)(puVar2 + 2) = 0x4002;
      FUN_0802689a(param_2);
    }
    FUN_080272e2(param_2,0);
    uVar3 = FUN_0802692e(param_2,0x30);
    *(undefined2 *)(iVar1 + (uint)param_2 * 2 + 0x11a) = uVar3;
  }
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08025f04 (GhidraScript)
void recovery_fn(byte param_1,byte param_2)

{
  undefined1 *puVar1;
  
  if (*(char *)((uint)param_2 + DAT_08025f94 + 0x117) != '\0') {
    *(undefined1 *)(DAT_08025f94 + (uint)param_2 + 0x117) = 0;
    puVar1 = DAT_08025fa4;
    if ((*(byte *)(DAT_08025f9c + (uint)param_1 * 0x1e + 0xc) & 3) >> 1 == 0) {
      *DAT_08025fa4 = 0x30;
      *(undefined2 *)(puVar1 + 2) = 0x7006;
      FUN_0802689a(param_2);
    }
    else {
      *DAT_08025fa4 = 0x30;
      *(undefined2 *)(puVar1 + 2) = 0x4006;
      FUN_0802689a(param_2);
    }
    FUN_080272e2(param_2,1);
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08025ff8 (GhidraScript)
undefined4 recovery_fn(void)

{
  FUN_08023678(DAT_0802668c,&stack0xfffffff8);
  FUN_08025fd8();
  return 0x10034000;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080261a6 (GhidraScript)
undefined4 recovery_fn(void)

{
  byte *pbVar1;
  undefined4 in_r3;
  byte bVar2;
  
  FUN_08025fc0(0x14);
  for (bVar2 = 0; pbVar1 = DAT_080266b0, bVar2 < 8; bVar2 = bVar2 + 1) {
    if ((int)((uint)*DAT_080266b0 << 0x18) < 0) {
      FUN_08023780(DAT_0802668c,0x4000);
    }
    else {
      FUN_08023788(DAT_0802668c,0x4000);
    }
    FUN_08025fc0(2);
    FUN_08025fc0(2);
    *pbVar1 = *pbVar1 << 1;
  }
  FUN_08023788(DAT_0802668c,0x4000);
  return in_r3;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08026838 (GhidraScript)
undefined4 recovery_fn(char param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  undefined4 uVar1;
  
  uVar1 = DAT_08027470;
  if (param_1 == '\x01') {
    FUN_08023780(DAT_08027470,0x1000);
    FUN_08023788(uVar1,0x100);
  }
  else if (param_1 == '\0') {
    FUN_08023780(DAT_08027470,0x100);
    FUN_08023788(uVar1,0x1000);
  }
  else {
    FUN_08023780(DAT_08027470,0x100);
    FUN_08023780(uVar1,0x1000);
  }
  return param_4;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08027e10 (GhidraScript)
undefined4 recovery_fn(void)

{
  undefined1 *puVar1;
  int iVar2;
  undefined1 uVar3;
  undefined4 in_r3;
  short unaff_r4;
  
  if ((*(byte *)(DAT_0802802c + 7) & 0x7f) >> 6 == 0) {
    *(byte *)(DAT_0802802c + 7) = *(byte *)(DAT_0802802c + 7) | 0x40;
    iVar2 = DAT_08028018;
    uVar3 = FUN_0801f28e(*(undefined1 *)
                          (DAT_08028020 + (uint)*(byte *)(DAT_08028018 + 0x40) * 0x1e + 3));
    puVar1 = DAT_08028004;
    if (*(char *)(iVar2 + 0x20) == '\0') {
      unaff_r4 = 1000;
    }
    else if (*(char *)(iVar2 + 0x20) == '\x01') {
      unaff_r4 = 0x5aa;
    }
    else if (*(char *)(iVar2 + 0x20) == '\x02') {
      unaff_r4 = 0x6d6;
    }
    else if (*(char *)(iVar2 + 0x20) == '\x03') {
      unaff_r4 = 0x834;
    }
    *DAT_08028004 = 0x57;
    *(undefined2 *)(puVar1 + 2) = 0x1c01;
    FUN_0802689a(uVar3,puVar1);
    *puVar1 = 0x79;
    *(undefined2 *)(puVar1 + 2) = 0xd932;
    FUN_0802689a(uVar3,puVar1);
    *puVar1 = 0x3a;
    *(undefined2 *)(puVar1 + 2) = 0x1000;
    FUN_0802689a(uVar3,puVar1);
    *puVar1 = 0x35;
    *(short *)(puVar1 + 2) = unaff_r4 * 10;
    FUN_0802689a(uVar3,puVar1);
    FUN_08025780(*(undefined1 *)(iVar2 + 0x40),uVar3,1);
    FUN_08023780(DAT_0802801c,2);
  }
  return in_r3;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08027ef4 (GhidraScript)
void recovery_fn(void)

{
  undefined1 *puVar1;
  int iVar2;
  undefined4 uVar3;
  int iVar4;
  undefined1 uVar5;
  
  if ((*(byte *)(DAT_0802802c + 7) & 0x7f) >> 6 != 0) {
    *(byte *)(DAT_0802802c + 7) = *(byte *)(DAT_0802802c + 7) & 0xbf;
    iVar4 = DAT_08028020;
    iVar2 = DAT_08028018;
    uVar5 = FUN_0801f28e(*(undefined1 *)
                          ((uint)*(byte *)(DAT_08028018 + 0x40) * 0x1e + DAT_08028020 + 3));
    puVar1 = DAT_08028004;
    *DAT_08028004 = 0x57;
    *(undefined2 *)(puVar1 + 2) = 0x1c00;
    FUN_0802689a(uVar5,puVar1);
    *puVar1 = 0x79;
    *(undefined2 *)(puVar1 + 2) = 0x9932;
    FUN_0802689a(uVar5,puVar1);
    if ((*(byte *)(iVar4 + (uint)*(byte *)(iVar2 + 0x40) * 0x1e + 0xc) & 3) >> 1 == 0) {
      *puVar1 = 0x30;
      *(undefined2 *)(puVar1 + 2) = 0x7046;
      FUN_0802689a(uVar5,puVar1);
    }
    else {
      *puVar1 = 0x30;
      *(undefined2 *)(puVar1 + 2) = 0x4046;
      FUN_0802689a(uVar5,puVar1);
    }
    *puVar1 = 0x3a;
    *(undefined2 *)(puVar1 + 2) = 0x40e3;
    FUN_0802689a(uVar5,puVar1);
    uVar3 = DAT_0802801c;
    FUN_08023788(DAT_0802801c,2);
    recovery_fn(*(undefined1 *)(iVar2 + 0x40),uVar5,0);
    if ((*DAT_08028024 != '\0' || *DAT_08028028 != '\0') || (*DAT_08028030 != '\0')) {
      FUN_08023780(uVar3,2);
      recovery_fn(*(undefined1 *)(iVar2 + 0x40),uVar5,1);
    }
  }
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 080289a4 (GhidraScript)
char recovery_fn(undefined4 param_1,undefined4 param_2,undefined4 param_3,byte param_4,
                undefined2 param_5,undefined4 param_6,undefined4 param_7,undefined4 param_8,
                undefined2 param_9)

{
  int iVar1;
  char cVar2;
  undefined4 uVar3;
  
  uVar3 = FUN_0802b1e0();
  iVar1 = DAT_08028c48;
  if (*DAT_08028c5c == '\0') {
    if (*(int *)(DAT_08028c48 + (uint)param_4 * 4) == 0) {
      *(undefined4 *)(DAT_08028c48 + (uint)param_4 * 4) = 1;
      FUN_0802b1e8(uVar3);
      FUN_08028c60(param_6,param_7,param_9);
      uVar3 = FUN_0802bcb6(param_1,param_2,param_3,param_9);
      cVar2 = FUN_0802b9f4(param_4,uVar3,param_6,param_5,param_7,param_8,param_9);
      if (cVar2 == '\0') {
        if (*DAT_08028c58 == '\x01') {
          FUN_0802b86c();
        }
      }
      else {
        uVar3 = FUN_0802b1e0();
        *(undefined4 *)(iVar1 + (uint)param_4 * 4) = 0;
        FUN_0802b1e8(uVar3);
      }
    }
    else {
      FUN_0802b1e8(uVar3);
      cVar2 = '(';
    }
  }
  else {
    FUN_0802b1e8(uVar3);
    cVar2 = '<';
  }
  return cVar2;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08028c78 (GhidraScript)
undefined8 recovery_fn(undefined2 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  undefined1 *puVar1;
  undefined4 uVar2;
  
  if (*DAT_08028d9c == '\0') {
    uVar2 = FUN_0802b1e0();
    puVar1 = (undefined1 *)*DAT_08028da0;
    if (*DAT_08028da0 != 0) {
      *DAT_08028da0 = *(int *)(*DAT_08028da0 + 4);
    }
    FUN_0802b1e8(uVar2);
    if (puVar1 != (undefined1 *)0x0) {
      *puVar1 = 3;
      *(undefined2 *)(puVar1 + 8) = param_1;
      *(undefined4 *)(puVar1 + 4) = 0;
      puVar1[0xf] = 0x3f;
      puVar1[0x10] = 0;
      FUN_0802b68a(puVar1);
    }
  }
  else {
    puVar1 = (undefined1 *)0x0;
  }
  return CONCAT44(param_4,puVar1);
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08029454 (GhidraScript)
undefined4 recovery_fn(void)

{
  undefined4 unaff_r7;
  
  FUN_0802c100(DAT_080294e4,0);
  FUN_08023788(DAT_080294e8,2);
  return unaff_r7;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08029468 (GhidraScript)
void recovery_fn(undefined2 param_1,undefined2 param_2,undefined4 param_3,undefined4 param_4)

{
  undefined4 uVar1;
  undefined2 uStack_30;
  undefined2 uStack_2e;
  undefined2 uStack_2c;
  undefined2 uStack_2a;
  undefined2 uStack_24;
  undefined2 uStack_22;
  undefined2 uStack_1e;
  undefined2 uStack_1c;
  undefined4 uStack_14;
  
  uVar1 = DAT_080294e4;
  uStack_30 = 0x69;
  uStack_2a = 0;
  uStack_2e = 0;
  uStack_2c = param_2;
  uStack_14 = param_4;
  FUN_0802c04a(DAT_080294e4,&uStack_30);
  FUN_0802c100(uVar1,0);
  uStack_24 = 0x60;
  uStack_22 = 1;
  uStack_1c = 0;
  uStack_1e = param_1;
  FUN_0802c080(uVar1,&uStack_24);
  FUN_0802c154(uVar1,8);
  FUN_0802c136(uVar1,1);
  FUN_0802c100(uVar1,1);
  FUN_08023780(DAT_080294e8,2);
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08029504 (GhidraScript)
void recovery_fn(void)

{
  undefined4 uVar1;
  undefined4 uVar2;
  int iVar3;
  undefined4 in_r3;
  undefined2 uStack_28;
  undefined1 uStack_26;
  undefined1 uStack_25;
  undefined4 uStack_24;
  undefined1 uStack_20;
  undefined1 uStack_1f;
  undefined4 uStack_1c;
  undefined4 uStack_18;
  undefined1 uStack_14;
  undefined4 uStack_10;
  
  uStack_10 = in_r3;
  uVar2 = recovery_fn(1);
  *DAT_08029768 = uVar2;
  FUN_0802aac2(0x200,1);
  FUN_0802aac2(0x400,1);
  uStack_28 = 0xc0;
  uStack_26 = 3;
  uStack_25 = 0;
  FUN_08023678(DAT_0802976c,&uStack_28);
  uStack_28 = 0x34;
  uStack_26 = 3;
  uStack_25 = 0;
  FUN_08023678(DAT_08029770,&uStack_28);
  uVar2 = DAT_08029774;
  uStack_24 = 0;
  uStack_20 = 0;
  uStack_1f = 0;
  uStack_1c = 0xe0000;
  uStack_18 = 0;
  uStack_14 = 1;
  FUN_0802c1a8(DAT_08029774,&uStack_24);
  uVar1 = DAT_08029778;
  uStack_24 = 0;
  uStack_20 = 0;
  uStack_1f = 0;
  uStack_1c = 0xe0000;
  uStack_18 = 0;
  uStack_14 = 1;
  FUN_0802c1a8(DAT_08029778,&uStack_24);
  FUN_0802c1f4(uVar1,1);
  FUN_0802c210(uVar1);
  do {
    iVar3 = FUN_0802c21a(uVar1);
  } while (iVar3 != 0);
  FUN_0802c22e(uVar1);
  do {
    iVar3 = FUN_0802c238(uVar1);
  } while (iVar3 != 0);
  FUN_0802c268(uVar1,6,1,1);
  FUN_0802c24c(uVar1,1);
  FUN_0802c37a(uVar1);
  FUN_0802c1f4(uVar2,1);
  FUN_0802c210(uVar2);
  do {
    iVar3 = FUN_0802c21a(uVar2);
  } while (iVar3 != 0);
  FUN_0802c22e(uVar2);
  do {
    iVar3 = FUN_0802c238(uVar2);
  } while (iVar3 != 0);
  FUN_0802c268(uVar2,7,1,1);
  FUN_0802c24c(uVar2,1);
  FUN_0802c37a(uVar2);
  return;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 08029632 (GhidraScript)
ulonglong recovery_fn(undefined1 param_1,undefined4 param_2,undefined4 param_3,undefined4 param_4)

{
  uint uVar1;
  undefined4 *puVar2;
  undefined4 uVar3;
  uint uVar4;
  undefined2 uVar5;
  ushort uVar6;
  int iVar7;
  uint uVar8;
  undefined4 uStack_20;
  undefined4 uStack_1c;
  undefined4 uStack_18;
  
  puVar2 = DAT_08029768;
  uStack_20 = param_2;
  uStack_1c = param_3;
  uStack_18 = param_4;
  FUN_08028cc6(*DAT_08029768,0,&uStack_20);
  uVar3 = DAT_08029778;
  FUN_0802c268(DAT_08029778,param_1,1,0);
  FUN_080294ec(1);
  FUN_0802c24c(uVar3,1);
  FUN_080294ec(1);
  do {
    iVar7 = FUN_0802c388(uVar3,2);
  } while (iVar7 == 0);
  FUN_080294ec(2);
  FUN_0802c37a(uVar3);
  FUN_0802c37a(uVar3);
  uVar5 = FUN_0802c37a(uVar3);
  uStack_1c = CONCAT22(uStack_1c._2_2_,uVar5);
  uVar5 = FUN_0802c37a(uVar3);
  uStack_1c = CONCAT22(uVar5,(undefined2)uStack_1c);
  uVar5 = FUN_0802c37a(uVar3);
  uStack_18 = CONCAT22(uStack_18._2_2_,uVar5);
  uVar6 = FUN_0802c37a(uVar3);
  uVar4 = uStack_18;
  uStack_18 = CONCAT22(uVar6,(undefined2)uStack_18);
  uVar8 = uStack_1c & 0xffff;
  uVar1 = uStack_1c >> 0x10;
  FUN_08028dac(*puVar2);
  return CONCAT44(uStack_20,((uint)uVar6 + (uVar4 & 0xffff) + uVar1 + uVar8) / 4) &
         0xffffffff0000ffff;
}

 (GhidraScript)  
REA-RESULT: END

REA-RESULT: BEGIN 0802d200 (GhidraScript)
undefined4 recovery_fn(void)

{
  undefined4 unaff_r7;
  
  func_0x0802d230();
  return unaff_r7;
}

 (GhidraScript)  
REA-RESULT: END
