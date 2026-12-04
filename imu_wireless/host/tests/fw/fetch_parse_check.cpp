// #Fnnn parser check: compiles the firmware's own resetParse() / fetchTrial() with stubs on the PC (g++), run by
// host/tests/test_fw_fetch_parse.py. Expected board replies for every input below.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <string>
#include <set>
#define USE_SD 1
std::string out;
void say(const char* fmt, ...) { char b[300]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a); out += b; out += "\n"; }
bool usbBinary = false, dumping = false, sdOk = true; char dumpName[32] = "";
std::set<std::string> card = {"TRIAL001.CSV", "TRIAL007.CSV", "TRIAL123.CSV"};
struct { bool exists(const char* n) { return card.count(n); } } sd;
void dumpStart(const char* n, bool usb) { say("START %s usb=%d", n, usb); }
void resetCmd(char k, char a, bool f) { say("RESET %c %c %d", k, a ? a : '-', f); }
#include "fw_region.inc"   // written by test_fw_fetch_parse.py: the .ino from "// #Fnnn" up to handleCmd
void feed(const char* s, bool usb = false) { for (; *s; s++) if (!resetParse(*s, usb)) say("CMD %c", *s); }
int fails = 0;
void expect(const char* in, const char* want) { out.clear(); feed(in); if (out != want) { fails++; printf("FAIL %s\n got:\n%s want:\n%s", in, out.c_str(), want); } else printf("ok   %-10s\n", in); }
int main() {
  expect("#F001", "START TRIAL001.CSV usb=0\n");
  expect("#F007p", "START TRIAL007.CSV usb=0\nCMD p\n");
  expect("#F123", "START TRIAL123.CSV usb=0\n");
  expect("#F050", "@dump none reason=no-such-file file=TRIAL050.CSV\n");
  expect("#F000", "@dump none reason=no-such-file file=TRIAL000.CSV\n");
  expect("#F0x1", "@dump none reason=bad-name file=-\nCMD 1\n");
  expect("#Pa", "RESET P a 0\n");
  expect("#!Lb", "RESET L b 1\n");
  expect("#T", "RESET T - 0\n");
  dumping = true; strcpy(dumpName, "TRIAL001.CSV");
  expect("#F007", "@dump busy file=TRIAL001.CSV\n");
  dumping = false; sdOk = false;
  expect("#F007", "@dump none reason=no-sd file=TRIAL007.CSV\n");
  sdOk = true; usbBinary = true; out.clear(); feed("#F001", true);
  if (out != "START TRIAL001.CSV usb=1\n") { fails++; printf("FAIL usb\n"); } else printf("ok   usb binary\n");
  printf(fails ? "%d FAILED\n" : "all passed\n", fails); return fails != 0;
}
