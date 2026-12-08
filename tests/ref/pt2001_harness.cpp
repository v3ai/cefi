// Runs rusEFI's own Pt2001Base (libfirmware pt2001.cpp, 4185dc5) against a scripted chip
// and prints the transcript of everything it does on the bus and pins.
// The same scenarios and the same chip model are in cefi's tests/test_pt2001.c.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <algorithm>
#include <vector>
#include <rusefi/pt2001.h>

struct Scn {
	int id;
	float vbatt;
	bool uv5;        // status bit1 set on the first read
	bool badId;
	bool noFlash;
	bool uv7;        // status bit0 set on the read before DRIVEN
	bool noDriven;   // chip never reports DRIVEN
	bool uvAfter;    // bit0 set on the last read
	bool errFlag;    // errorOnUnexpectedFlag returns true
	bool flagBad;    // flag0 reads high before
};

static std::string T;
static int sleepSum = 0;
static std::vector<int> sleeps;

class Fake : public Pt2001Base {
public:
	Scn s;
	uint16_t last = 0;
	int driven = 0;
	int readCount = 0;      // reads of the driver status
	int flagReads = 0;

	void log(const char *fmt, unsigned a = 0, unsigned b = 0) {
		char buf[64];
		snprintf(buf, sizeof buf, fmt, a, b);
		T += buf;
		T += "\n";
	}
	void acquireBus() override { log("ACQ"); }
	void select() override { log("SEL"); }
	void deselect() override { log("DESEL"); }
	void releaseBus() override { log("REL"); }
	uint16_t sendRecv(uint16_t tx) override {
		uint16_t rx = 0;
		if (last == 0xBAA1) {
			rx = s.badId ? 0x1234 : 0x9D12;
		} else if (last == 0xBA41) {          // read of 0x1D2, 1 word
			readCount++;
			rx = driven ? 0x10 : 0;
			if (s.noDriven) rx = 0;
			if (readCount == 1 && s.uv5) rx |= 0x2;
			if (s.uv7 && !driven && readCount >= 2) rx |= 0x1;
			if (s.uvAfter && driven && readCount >= 4) rx |= 0x1;
		} else if (last == 0xA001 || last == 0xA401) {  // flash check (0x100, 0x120)
			rx = s.noFlash ? 0 : 0x20;
		}
		log("X %04x", tx);
		last = tx;
		return rx;
	}
	void sendLarge(const uint16_t* data, size_t count) override {
		uint32_t h = 2166136261u;
		for (size_t i = 0; i < count; i++) { h ^= data[i]; h *= 16777619u; }
		log("B %u %08x", (unsigned)count, h);
	}
	void setResetB(bool st) override { log("RST %u", st); }
	void setDriveEN(bool st) override { driven = st; log("DRV %u", st); }
	bool readFlag0() const override {
		const_cast<Fake*>(this)->flagReads++;
		bool v = (flagReads == 1) ? s.flagBad : true;
		const_cast<Fake*>(this)->log("F %u", v);
		return v;
	}
	float getVbatt() const override { return s.vbatt; }
	float getBoostVoltage() const override { return 65; }
	float getBoostCurrent() const override { return 13; }
	float getPeakCurrent() const override { return 9.4f; }
	float getHoldCurrent() const override { return 3.7f; }
	float getPumpPeakCurrent() const override { return 5; }
	float getPumpHoldCurrent() const override { return 3; }
	uint16_t getTpeakOff() const override { return 10; }
	uint16_t getTpeakTot() const override { return 700; }
	uint16_t getTbypass() const override { return 10; }
	uint16_t getTholdOff() const override { return 60; }
	uint16_t getTHoldTot() const override { return 10000; }
	uint16_t getTBoostMin() const override { return 100; }
	uint16_t getTBoostMax() const override { return 400; }
	uint16_t getPumpTholdOff() const override { return 10; }
	uint16_t getPumpTholdTot() const override { return 10; }
	void onError(const char*) override {}
	bool errorOnUnexpectedFlag() override { return s.errFlag; }
	void sleepMs(size_t ms) override { sleeps.push_back((int)ms); log("SLEEP %u", (unsigned)ms); }
};

static uint32_t crc32(const std::string &s) {
	uint32_t c = 0xFFFFFFFFu;
	for (unsigned char ch : s) {
		c ^= ch;
		for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
	}
	return ~c;
}

int main(int argc, char **argv) {
	bool dump = argc > 1;
	Scn list[] = {
		// id vbatt uv5 badId noFlash uv7 noDriven uvAfter errFlag flagBad
		{0, 12, false, false, false, false, false, false, false, false},
		{1, 12, true,  false, false, false, false, false, false, false},
		{2, 12, false, true,  false, false, false, false, false, false},
		{3, 12, false, false, true,  false, false, false, false, false},
		{4, 12, false, false, false, true,  false, false, false, false},
		{5, 12, false, false, false, false, true,  false, false, false},
		{6, 12, false, false, false, false, false, true,  false, false},
		{7, 12, false, false, false, false, false, false, true,  true},
		{8, 5,  false, false, false, false, false, false, false, false},
		{9, 12, false, false, false, false, false, false, false, true},
	};
	for (const Scn &s : list) {
		Fake f;
		f.s = s;
		T.clear();
		sleeps.clear();
		bool ok = f.restart();
		char tail[64];
		snprintf(tail, sizeof tail, "RESULT %d fault %d status %04x", ok, (int)f.fault, f.status);
		T += tail;
		T += "\n";
		if (dump) { printf("== %d\n%s", s.id, T.c_str()); }
		printf("scn %d crc %08x lines %d sleeps", s.id, crc32(T), (int)std::count(T.begin(), T.end(), '\n'));
		for (int x : sleeps) printf(" %d", x);
		printf("\n");
	}
	return 0;
}
