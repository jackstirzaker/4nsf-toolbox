# How the stock navigation (navigon.exe) drives the Nuance speech engines

Source: `firmware/flash/NAVIGON/navigon.exe` from VW's Central_Europe update package (software 7.16.9), ARM mode, image base 0x10000.
Method: static disassembly only (capstone), nothing run on a unit or in the emulator.
Legend: CONFIRMED = read directly in the disassembly. INFERRED = deduced from register use; check before relying on it.

## 1. Calling convention of the imports

- Every import is reached through a 3-instruction thunk in .text near 0x84f5b0..0x84f6a0:
  `ldr ip,[pc,#4]; ldr ip,[ip]; bx ip` (CONFIRMED). Callers use plain `bl thunk`.
- Thunks: ttsUnInitialize 0x84f610, ttsClose 0x84f620, ttsSetOutDevice 0x84f630, ttsSetParamList 0x84f640,
  ttsOpen 0x84f650, ttsInitialize 0x84f660, crossmappingProcessText2Speech 0x84f670,
  crossmappingUnInit 0x84f680, crossmappingInit 0x84f690, postproc{Close 5b0, Reset 5c0, SetParam 5d0, SetOutDevice 5e0, Open 600}, CbOutNotifyPostProc 0x84f5f0.
- Return value 0 = success, anything else is stored as the error code at `this+0x25c` (CONFIRMED: every call is followed by `str r0,[r6,#0x25c]` and a test for zero).
- Engine "handles" are 8 bytes, passed as two consecutive 32-bit arguments (r0,r1 or r2,r3), e.g. `ldr r0,[r6,#0xac]; ldr r1,[r6,#0xb0]` (CONFIRMED pattern; "two dwords" is INFERRED from it).

## 2. Text-to-speech start-up (function around 0x749c20..0x74a180) - CONFIRMED order

| Step | Call | Arguments as seen |
|---|---|---|
| 1 | `vauto_ttsInitialize(&initStruct, &hSys)` at 0x749c8c | r0 = init struct on the stack (sp+0x88), r1 = out handle (this+0xa4, 8 bytes) |
| 2 | `vauto_ttsOpen(hSys.lo, hSys.hi, a, b, &hTts, &x)` at 0x749ccc | r0,r1 = hSys; r2,r3 = two values taken from the init struct (sp+0x94, sp+0xb0); stack: &hTts (this+0xac), &x (this+0x70) |
| 3 | `vauto_ttsSetParamList(hTts.lo, hTts.hi, params, 1)` x5 at 0x749d14, d58, d9c, de0, e24 | params = pointer to `{u32 id; u16 value}` (INFERRED: id stored as a word at sp+0x138, value as a halfword at sp+0x13c) |
| 4 | `vauto_postprocOpen(&hPost, &cfg, 4)` at 0x749ea0 | out handle this+0xbc, config on stack, third argument 4 |
| 5 | `vauto_postprocSetOutDevice(hPost, &{ctx, callback})` at 0x749f08 | callback = navigon's own function at **0x7489bc** (CONFIRMED address; it presumably feeds SDL audio, INFERRED) |
| 6 | `vauto_postprocSetParam(hPost, {id,value})` x3 at 0x749f44, f68, f8c | values from the settings object (this+0x4c, +0x48) |
| 7 | `vauto_ttsSetOutDevice(hTts, &{&hPost, CbOutNotifyPostProc})` at 0x749fa0 | so TTS output goes into the post-processor through `CbOutNotifyPostProc`, whose output goes to navigon's callback (CONFIRMED wiring) |
| 8 | `vauto_crossmappingInit(hTts, hSys, &hCm, &initStruct)` at 0x749fd8 | same init struct as step 1; out handle this+0xb4 |

SetParamList parameter ids and values used at start-up (CONFIRMED numbers, names UNKNOWN):
id 0x0f = a user setting (from `settings+0x50`), id 0x0d = 0x0c, id 0x0b = 2, id 0x0c = 1, id 0x02 = 0x4b (75).

Shut-down (0x74903c..0x749078 and 0x74a154..0x74a180): postprocReset, postprocClose, crossmappingUnInit, ttsClose, ttsUnInitialize.

## 3. Speaking a sentence - CONFIRMED call, INFERRED arguments

At 0x748e78: `vauto_crossmappingProcessText2Speech(hTts.lo, hTts.hi, &textArgs, hCm.lo, hCm.hi)`; the last handle word is passed on the stack.
`textArgs` (stack at sp+4): `{ 0, length, pointer-to-text }` (INFERRED). The text is counted with a byte loop (`ldrsb` until 0), so it is **8-bit text, not UTF-16** (INFERRED; likely ASCII/Latin-1 or UTF-8, not yet determined).
So the real "speak this" entry point is in `vauto_crossmapping.dll` (text normalisation), not in `vautov5.dll`.

## 4. Audio path

TTS -> `CbOutNotifyPostProc` -> post-processor -> callback 0x7489bc in navigon.exe -> SDL audio (navigon imports SDL_OpenAudio / SDL_MixAudio / SDL_PauseAudio, as documented in docs/system/navigation.md). Not yet read: what 0x7489bc does with the samples.

## 5. Speech recognition (VoCon via fl_core.dll) - call map only

navigon.exe imports 31 `FL_*` functions. The wrapper code that calls them sits at 0x50b500..0x511b00 and logs the failing function name (UTF-16 strings such as L"FL_GlobalsCreate") through a helper at 0x50b8f4.
CONFIRMED so far:
- `FL_GlobalsCreate(2, x, 0, &hGlobals)` at 0x50ea40; the handle (16 bytes) is kept at this+0x110..0x11c and passed by value in r0..r3 to later calls.
- Then `FL_GlobalsSetLoggingParams` (0x50ead4) and `FL_GlobalsSetCallbacks` (0x50eb00).
- `FL_AsrCreate(hGlobals, ..., &hAsr = this+0x16c, ..., 4, ...)` at 0x50ec0c.
- Other call sites (address only): FL_AsrSetParams 0x50cefc, FL_CtxCreate 0x50d1a4 and 0x50ff6c, FL_CtxAddTerminals 0x50dbb8 / 0x50dbfc / 0x511684, FL_CtxAddTerminalSeqs 0x50d588 / 0x50d5c8, FL_CtxMerge 0x510178, FL_CtxSaveContext 0x511a98, FL_RecogGeneric 0x50f54c, FL_RecogFromFeatures 0x510b90, FL_AsrSaveSessionData 0x50cda4, FL_PronGuessChainCreate 0x50b51c.
- Microphone: audioin_Open 0x508c40, SetVolume 0x508c60, Close 0x508c9c, Start 0x508cc0, Stop 0x508ce8, GetSamples 0x508d34, HasFrame 0x508d78; `Hardwarelayer!ActivateSRAudio` at 0x551f14 and 0x592d38; Get/SetMicVolume at 0x34e948.. and 0x592d94...
NOT yet read: argument layouts of the Ctx/Recog calls, the structure of a recognition result, how street-name vocabularies are fed to FL_CtxAddTerminals.

## 6. Open questions / next steps

1. Name the SetParamList ids (compare with any public Vocalizer for Automotive documentation) and find which id selects the voice.
2. Read the init struct built just before 0x749c8c (earlier part of the same function) - it should hold the voice/data paths.
3. Check what the `_tts.nfs` voice files are opened through (path is probably in the init struct).
4. Decide the text encoding by tracing sub_259d18 and the narrow-string class behind `this+0x244`.
5. Write a minimal CE test app: LoadLibrary the three DLLs, repeat steps 1-8 above, speak one fixed ASCII sentence into a buffer or SDL. Test on the unit; confirm whether it runs in the emulator.
6. Recognition: read 0x50d1a4 (FL_CtxCreate), 0x50f54c (FL_RecogGeneric) and the audioin loop.

## Reproducing this

    firmware/flash/NAVIGON/navigon.exe  (and fl_core.dll, vautov5.dll, vauto_*.dll, vocon*.dll alongside it)
    python -I arm_calls.py  navigon.exe 'vauto_tts|crossmapping' 18     # call sites with context
    python -I dump_range.py navigon.exe 0x749c20 0x74a180              # annotated disassembly of a range
    (needs: pip install pefile capstone)
