// SD card: one file per recording (TRIAL001.CSV, ...), repair after a power cut, and the flow-controlled download ('D').
// Carried over unchanged from the first teensy_imu_wifi (it has nothing to do with the IMUs). Included once, by the .ino.
#pragma once
#if USE_SD
// The next file is created and pre-allocated while idle ("armed"), so 'S' only flips a flag. Frames go into a RAM
// ring buffer; one 512-byte sector is written whenever the card is not busy, so the card's occasional 10-100 ms
// erase pauses never block the frame loop.
const uint64_t SD_FILE_BYTES = 256ULL << 20;    // pre-allocated per file: ~85 min at 100 frames/s
SdFs sd; FsFile sdFile;
RingBuf<FsFile, 256 * 512> rb;                  // 128 KB = ~4 s of frames
bool sdOk = false, armed = false, trialOpen = false;
char trialName[16] = "", lastTrial[16] = "";
uint32_t trialFrames = 0, sdOverruns = 0, sdMaxUsed = 0;
const uint32_t SD_SAVE_US = 1000000;           // save the file every second: a power cut loses at most ~1 s
uint32_t lastSaveUs = 0, maxSaveUs = 0;
char bootReport[160] = "", repairedName[32] = "";
uint32_t sdFreeMb = 0;                        // at power-up (counting free space can take seconds on FAT32)

// ---- repair after a power cut (runs at power-up, before the pods start) ----
static char scanBuf[32768];
uint64_t lastGoodByte(FsFile& f, uint64_t size) {
  f.rewind();
  uint64_t pos = 0, good = 0; int commas = -1; long lastF = -1; uint32_t lastT = 0;
  static char line[2400]; int L = 0; bool started = false;   // frame lines with extras + magnetometer: ~1400 characters
  while (pos < size) {
    int n = f.read(scanBuf, sizeof scanBuf);
    wdtFeed();
    if (n <= 0) break;
    for (int i = 0; i < n; i++, pos++) {
      char c = scanBuf[i];
      if (c != '\n') { if (L >= (int)sizeof line - 1) return good; line[L++] = c; continue; }
      line[L] = 0;
      int k = 0; for (int j = 0; j < L; j++) if (line[j] == ',') k++;
      if (!started) {
        if (strncmp(line, "F,frame,t_us", 12) != 0) return 0;
        commas = k; started = true;
      } else {
        if (line[0] != 'F' || line[1] != ',' || k != commas) return good;
        char* e; long fr = strtol(line + 2, &e, 10); uint32_t t = strtoul(e + 1, nullptr, 10);
        if (lastF >= 0 && (fr <= lastF || fr > lastF + 2000 || (uint32_t)(t - lastT) > 30000000)) return good;
        lastF = fr; lastT = t;
      }
      good = pos + 1; L = 0;
    }
  }
  return good;
}

void repairFiles() {
  FsFile dir, f; int fixed = 0, removed = 0; char nm[32], first[32] = "";
  if (!dir.open("/")) return;
  while (f.openNext(&dir, O_RDWR)) {
    f.getName(nm, sizeof nm);
    if (strncmp(nm, "TRIAL", 5) != 0 || f.isDir()) { f.close(); continue; }
    uint64_t size = f.fileSize(), keep = lastGoodByte(f, size);
    if (keep == 0) { f.remove(); removed++; continue; }
    if (keep != size) { f.truncate(keep); fixed++; if (!first[0]) strcpy(first, nm); strcpy(repairedName, nm); }
    else f.truncate(size);
    f.close();
  }
  dir.close();
  snprintf(bootReport, sizeof bootReport, "repaired %d file(s)%s%s, removed %d empty", fixed, fixed ? " e.g. " : "", first, removed);
}

void armTrial() {
  armed = false;
  if (!sdOk) return;
  for (int n = 1; n < 1000; n++) { snprintf(trialName, sizeof trialName, "TRIAL%03d.CSV", n); if (!sd.exists(trialName)) break; }
  if (!sdFile.open(trialName, O_RDWR | O_CREAT | O_TRUNC) || !sdFile.preAllocate(SD_FILE_BYTES)) {
    say("# SD: cannot create %s", trialName); sdFile.close(); return;
  }
  static uint8_t zeros[512];
  if (sdFile.write(zeros, sizeof zeros) != sizeof zeros || !sdFile.sync() || !sdFile.seekSet(0)) {
    say("# SD: cannot prepare %s", trialName); sdFile.close(); return;
  }
  rb.begin(&sdFile);
  armed = true;
}

void sdWrite(const char* s, size_t n) {
  if (rb.bytesFree() < n) { sdOverruns++; return; }   // never block: count it (the frame is still on the link)
  rb.write(s, n);
}

void startTrial() {
  lastSaveUs = micros();
  trialOpen = true; trialFrames = 0; sdOverruns = 0; sdMaxUsed = 0;
  static char b[HEADER_MAX]; int L = headerLine(b, sizeof b); b[L++] = '\n'; sdWrite(b, L);
}

void closeTrial() {
  rb.sync(); sdFile.truncate(); sdFile.close(); trialOpen = false;
  strcpy(lastTrial, trialName);
  say("# SD: %s closed: %lu frames, %lu buffer overruns, max buffer %lu bytes", trialName,
      (unsigned long)trialFrames, (unsigned long)sdOverruns, (unsigned long)sdMaxUsed);
  armTrial();
}

void sdService() {
  if (!trialOpen) return;
  size_t n = rb.bytesUsed(); if (n > sdMaxUsed) sdMaxUsed = n;
  if (n >= 512 && !sdFile.isBusy()) rb.writeOut(512);
  else if ((int32_t)(micros() - lastSaveUs) >= (int32_t)SD_SAVE_US && !sdFile.isBusy()) {
    uint32_t t = micros(); sdFile.sync(); lastSaveUs = micros();
    if (lastSaveUs - t > maxSaveUs) maxSaveUs = lastSaveUs - t;
  }
  if (sdFile.curPosition() + n > SD_FILE_BYTES - 65536) {      // file full (~70 min): go on in the next file
    closeTrial();
    if (armed) { startTrial(); say("@rec next file=%s", trialName); }
  }
}

// ---- 'D': send a closed file to the PC in 'D' packets, paced by the PC's 'n' acknowledgements ----
// Sending runs a little in every loop, so the frames and the live stream keep going during a download.
const uint32_t DUMP_ACK = 4096, DUMP_WIN = 16384, DUMP_CHUNK = 240, DUMP_TIMEOUT_MS = 5000;
FsFile dumpF; bool dumping = false, dumpUsb = false;
uint32_t dumpSize = 0, dumpSent = 0, dumpAcked = 0, dumpAckMs = 0;
char dumpName[32] = "";

void dumpStart(const char* name, bool usb) {
  if (dumping) { say("@dump busy file=%s", dumpName); return; }
  if (!name[0]) { say("@dump none reason=no-file"); return; }
  if (trialOpen && !strcmp(name, trialName)) { say("@dump none reason=recording"); return; }
  if (!dumpF.open(name, O_RDONLY)) { say("@dump none reason=cannot-open file=%s", name); return; }
  strncpy(dumpName, name, sizeof dumpName - 1);
  dumpSize = dumpF.fileSize(); dumpSent = dumpAcked = 0; dumpAckMs = millis(); dumping = true; dumpUsb = usb;
  say("@dump begin file=%s bytes=%lu ack=%lu", dumpName, (unsigned long)dumpSize, (unsigned long)DUMP_ACK);
}

void dumpEnd(const char* how) {
  dumpF.close(); dumping = false;
  say("@dump %s file=%s bytes=%lu", how, dumpName, (unsigned long)dumpSent);
}

void dumpService() {
  if (!dumping) return;
  if (dumpAcked >= dumpSize) { dumpEnd("end"); return; }
  if (millis() - dumpAckMs > DUMP_TIMEOUT_MS) { dumpEnd("timeout"); return; }
  for (int k = 0; k < 4 && dumpSent < dumpSize && dumpSent - dumpAcked < DUMP_WIN; k++) {
    int room = dumpUsb ? Serial.availableForWrite() : Serial2.availableForWrite();
    if (room < (int)(DUMP_CHUNK + 1024)) return;           // keep room for the frames
    uint8_t b[4 + DUMP_CHUNK];
    memcpy(b, &dumpSent, 4);
    int n = dumpF.read(b + 4, DUMP_CHUNK);
    if (n <= 0) { dumpEnd("error"); return; }
    if (dumpUsb) putPkt(Serial, 'D', b, 4 + n, true); else putPkt(Serial2, 'D', b, 4 + n, true);
    dumpSent += n;
  }
}

void dumpAck() {
  if (!dumping) return;
  dumpAcked += DUMP_ACK; if (dumpAcked > dumpSize) dumpAcked = dumpSize;
  dumpAckMs = millis();
}
#endif
