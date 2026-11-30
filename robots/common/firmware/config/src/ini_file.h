#pragma once

// INI 형식 해석. 아두이노에 의존하지 않는다.
//
//   ; 주석 (# 도 된다. 줄 전체만 주석이 되고, 값 뒤에 붙은 ; # 는 값의 일부다)
//   [section]
//   key = value
//
// - 키·값의 앞뒤 공백은 지운다. 따옴표는 해석하지 않는다
// - 섹션 앞의 키는 섹션 이름이 빈 문자열("")이다
// - 같은 키가 여러 번 나오면 마지막 값을 쓴다
// - CRLF 줄바꿈과 UTF-8 BOM을 허용한다

#include <stddef.h>
#include <stdint.h>

class IniFile {
 public:
  static constexpr size_t kMaxTextSize = 2048;
  static constexpr size_t kMaxEntries = 32;

  // text를 내부 버퍼로 복사해 해석한다. 실패하면 false이고 항목은 하나도 남지 않는다
  bool parse(const char* text, size_t len);

  // 없으면 nullptr
  const char* get(const char* section, const char* key) const;

  // 부호 없는 10진수 정수. 없거나 형식이 틀리면 false
  bool getUint(const char* section, const char* key, uint32_t& out) const;

  size_t size() const { return entryCount_; }

  // parse 실패 이유와 줄 번호 (1부터, 줄과 무관한 오류는 0)
  const char* error() const { return error_; }
  size_t errorLine() const { return errorLine_; }

 private:
  struct Entry {
    const char* section;
    const char* key;
    const char* value;
  };

  bool fail(const char* error, size_t line);

  char text_[kMaxTextSize + 1];
  Entry entries_[kMaxEntries];
  size_t entryCount_ = 0;
  const char* error_ = nullptr;
  size_t errorLine_ = 0;
};
