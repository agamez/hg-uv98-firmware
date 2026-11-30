/* REA session 81 (goal c4759a83 p2/t2a): the RTOS task-lattice + the
 * dispatch chain, fresh Ghidra 12.1.4 decompiles (raw-arm, image base
 * 0x8004000 = file offset + 0x08004000). Evidence ids:
 *   08023fb0/08026200: ev_9994fa61cb26b84118c55d1aa7edc5b609c5354d1907dd1cab5b4e72e0a1b138 batch
 *   0801bfb8 chain: ev_b0a5f2948a4f1503e68cafaf6e570caf5dc655aeb921f26e8c9de3ca832e33ff
 *   0801c95e/0801cf5e: ev_193d106fc06cdc3648e6e8e519e529c04f648c53d7282ed8db8baa97ad4301a1
 *   080201aa/0801cfd0/0801cdfc: batch_decompile (same fresh session)
 *   08019d4c callers/0801b198/08014cd4: ev_faf9edb4.../ev_fe8e0145.../batch
 *   08024106/08024606/08024a1a/0801e1a0/080203d0: fresh batch
 *   080281a6/080296ca: fresh batch (key_scan + the ADC mux)
 *
 * THE TASK LATTICE (the fresh segmentation differs from the s69-era
 * archives; the function boundaries below = what the fresh Ghidra sees):
 *
 * 0x0802d178 region = the MAIN TASK body (the s69 batch had it; the
 * fresh import ABSORBS it: no procedure start recognized there — the
 * body was hand-verified from the raw Thumb bytes: BL-calls at
 * 0x0802d17c (FUN_0802c0d0?), 0x0802d180, 0x0802d18a, 0x0802d190
 * (FUN_08019f4c), 0x0802d1a8, 0x0802d1ac, 0x0802d1b0, 0x0802d1c2;
 * the topsta counter = *(short*)(DAT_0802d1d8+0x166) (incremented per
 * inner iteration, reset on ==0x11; DAT_0802d1d8 = the literal
 * 0x20001f74; the fn table at 0x080439a0). Structure (the s69 decompile,
 * re-read): do { do { wait-ish(0x1e=30) ; topsta++ } while (flag ==
 * +0x119 char==0); three fn calls; } while (topsta != 0x11); topsta=0;
 * one fn call. = THE MAIN TASK PASS = per ~30 ticks with a 17-pass
 * outer housekeeping beat.
 *
 * 0x08023fb0(h,m,s,frac) = the OS delay: total_ms = (h*0xe10+m*0x3c+s)
 * *1000 + frac-ish; loops FUN_08023f4c(0xffff) + FUN_08023f4c(0x8000)
 * x2 per the high half. NOT the pass tick (a plain delay).
 *
 * 0x0801b664 = a task body: do { FUN_08023fb0(0,0,0,1) } while
 * (*(_DAT_0801b9a0+0x119) == 0); *(int*)(base+0x19)++; (short)(+0x1d)++;
 * if the int counter == 8: { reset; func_080226f4(); func_08026200();
 * [the byte-queue consumer]; func_08024c24(); func_08023542(); if
 * (*_DAT_0801b9a4 & 0x7f)>>6==0 { 257a8/258f8/25acc }; FUN_08021a94();
 * func_08022320(); func_08025a4c(); }  if (short(+0x1d) == 500) {
 * reset; 1e09c/deb6/1e1a0/25d08/225dc/224f4/df70 } } while(true);
 * = the 1-ms-spun EVENT WAITER with the EVERY-8TH housekeeping (the
 * +0x19 int16?? = 8 x 1ms = ~8ms beat) and the 500-short beat (the
 * FUN_0801e1a0 call inside = the AUTOREPEAT-DWELL TICKER!!).
 *
 * 0x0801b704 = the 500-ms housekeeping twin (delay(0,0,0,500);
 * func_080234cc() once per pass).
 *
 * 0x08014dea = the 10-ms monitor twin (delay(0,0,0,10); the +0x7c;
 * func_08024106(); the battery flags; the 0x14-threshold at +0x7c/86).
 *
 * = THE HOLD-COUNTER DWELL TICKER: 0x0801e1a0 (fresh):
 *   void FUN_0801e1a0(void) {
 *     if (*(char *)(DAT_0801e2c8 + 0x1f) != 0) return;    // the gate
 *     *(short *)(DAT_0801e2cc + 0x25) += 1;               // the ticker++ (short)
 *     if (((ushort)((*(byte *)(iVar1 + 0x3b) + 5) * 2) <= *(ushort *)(iVar2 + 0x25))
 *         && (*(char *)(iVar1 + 0x2f) == 0)) {
 *       *(char *)(iVar1 + 0x2f) = 1;                      // the autorepeat armed
 *       FUN_0801fc50();                                   // the teardown?
 *       if (mode键 not in ") * { g h i j"): FUN_08019d4c(*DAT_0801e9f8);  // THE DISPATCH
 *       ... reset the ticker
 *     }
 *     if ((*DAT_0801e5cc & 7) >> 2 != 0) {
 *       *(int *)(iVar2 + 0x21) += 1;                      // THE 0x21-COUNTER WRITE
 *     }
 *   }
 * = called from 0x0801b664's every-500-short block (the +0x1d short ==
 * 500 path: fns = [FUN_0801e09c, FUN_0801deb6, FUN_0801e1a0, ...])
 * AND from the fresh dispatch callers-analysis = a direct FUN_08019d4c
 * caller. CONCLUSION: the dispatch's hold counter (the u32 at
 * APP2+0x21, README: keys 11/12 repeat-fire every pass once the count
 * > 39) = incremented by FUN_0801e1a0 per activation when the
 * (*DAT_0801e5cc & 7)>>2 flag = set. FUN_0801e1a0 = called in the
 * every-8/500 housekeeping group of the 1-ms task (0x0801b664) —
 * i.e. THE DWELL TICKER'S CADENCE = the 1-ms task's flag-wait beat,
 * NOT the 30-tick main pass. (the +0x21 writer audit continues: the
 * caller chain between the b664 housekeeping and the app ctx at
 * DAT_0801e2c8/0x0801e2cc = the short-pointer identity for the +0x3b
 * threshold's formula = = the (b+5)*2 <= count arm condition.)
 *
 * 0x08026200 = the per-byte drip consumer of the width-coded bus
 * (0802601e: per-bit dly6/dly2 (1) vs dly2/dly6 (0), the byte copy at
 * DAT_0802669c + the ';' (0x3b) offset trick, the queue depth at
 * DAT_08026690, the partial-flush/stop services). NOT the display
 * parallel bus.
 *
 * 0x0801bfb8 (the blit, 2388 bytes) callers:
 *   FUN_0801c95e (the single-glyph label entry) and FUN_0801cf5e (the
 *   14-loop digit wrapper).
 *   = the row render's lower fns. FUN_0801c95e callers: 0x0801cb60,
 *   0x0801cc0c, 0x0801ce0c, 0x0801cebc, 0x0801d4f8, 0x0801d68c.
 *   FUN_0801cf5e callers: 0x0801cfd0 ONLY.
 *   0x0801cfd0 (fresh):
 *     local_c = param_2 & 0xff; local_a = (param_2>>16) & 0xff; the
 *     start = local_c-ish; if (param_1 == 0) FUN_0801cd32(local8*17 +
 *     localc, 1, 0x9e, 0x10); else if ((local9 > 4) || (mode !=
 *     'b'/'c')) { loop i<=local_a: FUN_0801cf5e(cVar1 + start,
 *     table[i], 4, ...); local8++; cVar1 += 0x11; } — the DIGIT-ROW
 *     BURST MULTIPLEXER (+17 = the digit pitch).
 *     caller: FUN_08014cd4 = the RSSI-BAR text (its caller =
 *     0x0801a69c = ANOTHER family).
 *
 * 0x080201aa (fresh, the FULL tail): the step logic + the PLL
 * write-back (FUN_0801a8da) + the row/scan renders (FUN_0801ab36 +
 * FUN_0801a7aa) + the edge case (FUN_0801d8c0 x2) — all INLINE per
 * call; **FUN_080201aa CONTAINS NO WAIT LOOP** (confirmed AGAIN at the
 * freshest decompile).
 *
 * 0x080203d0 (fresh): the PEAK-SCAN state machine (the counter at
 * +0x3f < 4 gates the step (FUN_080201aa) vs the backtrack+3-render +
 * step: per 4 activations). DIFFERENT LANE (the RSSI-peak search);
 * the IMPORTANT evidence: an EXPLICIT per-4S step gate ELSEWHERE in
 * the firmware = the codebase pattern = per-k counters are native.
 *
 * 0x08024106 (fresh, the key-scan entry): if FUN_0802375e(bit 0x400):
 * the (pbVar1[8]&0xc)==0 branch -> FUN_080247cc()/FUN_0802445e();
 * else FUN_080242b8()+the flags; else (the idle):
 *      *DAT_08024e20 = 0;
 *      if ((pbVar1[8] & 0xc) == 0) { FUN_08024606(); FUN_08024a1a(); }
 * = per key-scan pass: TWO handlers (0x08024606 + 0x08024a1a) both
 * sub-dispatch (FUN_08019d4c gated by the mode NOT in "ghij") AND
 * both call FUN_0801baa4(0x1e) = **the os wait of 0x1e = 30 ticks** =
 * THE 30-TICK PASS DWELL (inside the handler!).
 *
 * 0x080281a6 (fresh): the key scan matrix (= the A/B/C ladder reads +
 * the band tables at 661..3253 / 671..1751) per the README facts.
 * 0x080296ca (fresh): the ADC readout (FUN_08028cc6 + the compute +
 * the SPI-like ops + the (x+y+z+w)/4 averaging) = THE TWO-IN-ONE.
 * 0x080282dc = the key_get_code features per the README (the maps).
 *
 * ===== THE PASS/SLICE MODEL (t2a's conclusion so far) =====
 * The +5kHz step fn = FUN_080201aa (per the earlier note "FUN_080201aa
 * (0/..)"; the slice = WAITLESS: the step + the row render = ~4,702
 * events = ~the ONE render per step). The recon's model = the
 * deterministic 7/pass quantizer (n = ((hold_pass & 3) == 3) ? 6 : 7)
 * with the recon's pass = THE 30-tick dwell (the 0x0801baa4(0x1e) in
 * 0x08024106's handlers = 36.6ms at 1.22ms/tick? = THE SAME pass the
 * orig's hold = 82 passes × 36.59ms = 554 ✓ / = the SHORT's 9.6-10.9
 * passes in 0.4s = ~41.7-36.6/pass ✓).
 *
 * THE OPEN t2a pieces (next turn): (1) the 0x0801e1a0's ((+0x3b)+5)*2
 * <= +0x25 arm rule decompiled compositions (the ctx DAT_0801e2c8/
 * DAT_0801e2cc = the APP_STATE aliases? = identifies the APP2+0x21
 * dweller); (2) the FUN_08019910's keys-11/12 long-press branch
 * (already archived) vs the dispatch's key==0x0b/0xc lanes (the
 * +0x21>0x27 condition) => the true single-fire cadence: 1 step per
 * pass when +0x21 crosses 0x27-0x28 per the README's "the repeat fires
 * EVERY pass once the hold exceeds 40" indicates: 1 SLICE PER 30-TICK
 * PASS — i.e. 82-pass LONG => 82 slices. BOUNDARY check against the
 * measured 554: MUST RESOLVE before touching the recon (the pass =
 * maybe a SECOND smaller cadence inside the dispatch — the fresh
 * evidence is TENTATIVE AND CONFLICTING with the 554 = 6.75/pass
 * established arithmetic; the recon-mirror change = DON'T GUESS).
 */
