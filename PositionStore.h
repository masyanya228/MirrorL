#pragma once
// 0..959: 60 снимков, 960..1007: три карты, 1008..1023: резерв.
// Формат одинаков для двух независимых скетчей. Слот 2 не используется.
namespace Nv {
const uint8_t count = 60;
struct Record {
  uint8_t pos[8];
  uint32_t seq;
  uint8_t mask, tag;
  uint16_t crc;
};
struct Map {
  uint8_t bad[8];
  uint8_t reset, tag, reserved[4];
  uint16_t crc;
};
static_assert(sizeof(Record)==16 && sizeof(Map)==16, "EEPROM layout");
Record current;
Map table;
int8_t active = -1;
bool locked = false;
bool error = false;

// CRC-16/CCITT-FALSE
uint16_t checksum(const void *p) {
  const uint8_t *b = (const uint8_t *)p;
  uint16_t crc = 0xFFFF;
  for (uint8_t i=0; i<14; ++i) {
    crc ^= uint16_t(b[i]) << 8;
    for (uint8_t j=0; j<8; ++j)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

bool blank(const void *p) {
  for (uint8_t i=0; i<16; ++i)
    if (((const uint8_t*)p)[i] != 0xFF) return false;
  return true;
}

template<class T> void readBlock(uint8_t i, T &obj) {
  EEPROM.get(16 * i, obj);
}

template<class T> bool writeBlock(uint8_t i, const T &obj) {
  for (uint8_t n=0; n<2; ++n) {
    EEPROM.put(16 * i, obj); // update каждого изменённого байта, CRC последней
    T check;
    readBlock(i, check);
    if (!memcmp(&check, &obj, 16) && (blank(&check) || checksum(&check)==check.crc))
      return true;
  }
  return false;
}

bool bad(uint8_t i) { return table.bad[i/8] & (1 << (i%8)); }

bool enough() {
  uint8_t good = 0;
  for (uint8_t i=0; i<count; ++i)
    if (!bad(i) && ++good==2) return true;
  return false;
}

void invalidate() {
  error = true;
  active = -1;
  memset(&current, 0, sizeof(current));
}

void block() {
  invalidate();
  locked = true;
}

bool syncMap() {
  table.tag = 0xB6;
  table.crc = checksum(&table);
  bool ok = true;
  for (uint8_t i=count; i<count+3; ++i) {
    Map old;
    readBlock(i, old);
    if (memcmp(&old, &table, 16) && !writeBlock(i, table)) ok = false;
  }
  if (!ok || !enough()) block();
  return !locked;
}

bool loadMap() {
  Map copies[3];
  bool valid[3];
  for (uint8_t i=0; i<3; ++i) {
    Map &m = copies[i];
    readBlock(count+i, m);
    // При прерванной первой инициализации пустая копия равна нулевой карте.
    if (blank(&m)) {
      memset(&m, 0, sizeof(m));
      m.tag = 0xB6;
      m.crc = checksum(&m);
    }
    valid[i] = m.tag==0xB6 && m.reset<=1 && m.crc==checksum(&m);
  }
  for (uint8_t i=0; i<3; ++i) {
    uint8_t j = (i+1)%3;
    if (valid[i] && valid[j] && !memcmp(&copies[i], &copies[j], 16)) {
      table = copies[i];
      return syncMap();
    }
  }
  block();
  return false;
}

bool validRecord(const Record &r) {
  if (r.tag!=0xC2 || !r.mask || (r.mask & ~SLOT_MASK) || r.crc!=checksum(&r)) return false;
  for (uint8_t i=0; i<4; ++i)
    if ((r.mask & (1<<i)) && (!inRange(r.pos[2*i]) || !inRange(r.pos[2*i+1]))) return false;
  return true;
}

void load() {
  if (!loadMap()) return;
  if (table.reset) { invalidate(); return; }
  for (uint8_t i=0; i<count; ++i) {
    if (bad(i)) continue;
    Record r;
    readBlock(i,r);
    if (blank(&r)) continue;
    if (!validRecord(r)) {
      invalidate();
      table.reset = 1;
      syncMap();
      return;
    }
    if (active<0 || int32_t(r.seq-current.seq)>0) {
      current = r;
      active = i;
    }
  }
}

bool retire(uint8_t i) {
  table.bad[i/8] |= 1 << (i%8);
  return syncMap();
}

// Пока reset установлен, ни один старый снимок нельзя загрузить после сбоя питания.
bool clean() {
  Record empty;
  memset(&empty, 0xFF, sizeof(empty));
  for (uint8_t i=0; i<count; ++i) {
    if (bad(i)) continue;
    Record r;
    readBlock(i,r);
    if (!blank(&r) && !writeBlock(i,empty) && !retire(i)) return false;
  }
  return true;
}

bool save(uint8_t s, uint8_t v, uint8_t h) {
  if (locked || s>3 || !(SLOT_MASK & (1<<s)) || !inRange(v) || !inRange(h)) return false;
  if ((current.mask & (1<<s)) && abs(int(v)-current.pos[2*s])<=TOL
      && abs(int(h)-current.pos[2*s+1])<=TOL) return false;
  uint8_t i = (active+1)%count;
  if (table.reset && !clean()) return false;
  for (uint8_t n=0; n<count; ++n, i=(i+1)%count) {
    if (bad(i) || i==active) continue;
    Record next = current;
    next.tag = 0xC2;
    next.seq++;
    next.mask |= 1<<s;
    next.pos[2*s] = v;
    next.pos[2*s+1] = h;
    next.crc = checksum(&next);
    if (!writeBlock(i,next)) {
      // После отказа заново подтверждаем только запрошенное положение.
      invalidate();
      bool first = !table.reset;
      table.reset = 1;
      if (!retire(i) || (first && !clean())) return false;
      continue;
    }
    if (table.reset) {
      table.reset = 0;
      if (!syncMap()) return false;
    }
    current = next;
    active = i;
    error = false;
    return true;
  }
  block();
  return false;
}
} // namespace Nv
