#include "ini_file.h"

#include <string.h>

namespace {

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r'; }

// 앞뒤 공백을 지운 시작 위치를 돌려준다. 뒤쪽은 '\0'으로 잘라 낸다
char* trim(char* s) {
  while (isSpace(*s)) ++s;
  char* end = s + strlen(s);
  while (end > s && isSpace(end[-1])) --end;
  *end = '\0';
  return s;
}

bool parseUint(const char* s, uint32_t& out) {
  if (*s == '\0') return false;
  uint64_t value = 0;
  for (; *s != '\0'; ++s) {
    if (*s < '0' || *s > '9') return false;
    value = value * 10 + uint64_t(*s - '0');
    if (value > UINT32_MAX) return false;
  }
  out = uint32_t(value);
  return true;
}

}  // namespace

bool IniFile::fail(const char* error, size_t line) {
  entryCount_ = 0;
  error_ = error;
  errorLine_ = line;
  return false;
}

bool IniFile::parse(const char* text, size_t len) {
  entryCount_ = 0;
  error_ = nullptr;
  errorLine_ = 0;
  if (len > kMaxTextSize) return fail("파일이 너무 크다", 0);

  memcpy(text_, text, len);
  text_[len] = '\0';
  if (memchr(text_, '\0', len) != nullptr) return fail("NUL 문자가 있다", 0);

  char* cursor = text_;
  if (strncmp(cursor, "\xEF\xBB\xBF", 3) == 0) cursor += 3;  // UTF-8 BOM

  const char* section = "";
  for (size_t lineNo = 1; cursor != nullptr; ++lineNo) {
    char* line = cursor;
    char* newline = strchr(cursor, '\n');
    if (newline != nullptr) {
      *newline = '\0';
      cursor = newline + 1;
    } else {
      cursor = nullptr;
    }

    line = trim(line);
    if (*line == '\0' || *line == ';' || *line == '#') continue;

    if (*line == '[') {
      char* close = strchr(line, ']');
      if (close == nullptr || close[1] != '\0') return fail("섹션 줄은 [이름] 형식이어야 한다", lineNo);
      *close = '\0';
      section = trim(line + 1);
      if (*section == '\0') return fail("섹션 이름이 비었다", lineNo);
      continue;
    }

    char* eq = strchr(line, '=');
    if (eq == nullptr) return fail("'='가 없다", lineNo);
    *eq = '\0';
    const char* key = trim(line);
    if (*key == '\0') return fail("키가 비었다", lineNo);
    if (entryCount_ == kMaxEntries) return fail("항목이 너무 많다", lineNo);
    entries_[entryCount_++] = {section, key, trim(eq + 1)};
  }
  return true;
}

const char* IniFile::get(const char* section, const char* key) const {
  for (size_t i = entryCount_; i > 0; --i) {  // 마지막 값이 이기도록 뒤에서부터 찾는다
    const Entry& e = entries_[i - 1];
    if (strcmp(e.section, section) == 0 && strcmp(e.key, key) == 0) return e.value;
  }
  return nullptr;
}

bool IniFile::getUint(const char* section, const char* key, uint32_t& out) const {
  const char* value = get(section, key);
  return value != nullptr && parseUint(value, out);
}
