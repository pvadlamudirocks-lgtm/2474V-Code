#pragma once
#include <cstdio>
#include <cstdarg>
#include <cstring>
namespace robot::diagnostics {
// Same bounded token-fragment formatter as the corrected EZ observer.
// sink runs only in the diagnostic task. Counters are diagnostic-task-owned.
class AsciiFormatter {
    using Sink=std::size_t(*)(const char*,std::size_t);
    Sink sink_;
public:
    explicit AsciiFormatter(Sink sink):sink_(sink){}
unsigned io_errors=0,format_errors=0;
// Only the existing background task calls this formatter. No global serial-mode changes.
// Format the logical record first, reject truncation/non-ASCII, then emit whole tokens
// in bounded fragments. NUL terminators are never transmitted.

void line(const char* format,...) __attribute__((format(printf,2,3))) {
  char record[2048];
  va_list args;va_start(args,format);
  const int n=std::vsnprintf(record,sizeof(record),format,args);va_end(args);
  if(n<0 || static_cast<unsigned>(n)>=sizeof(record)){++format_errors;return;}
  for(int i=0;i<n;++i){const unsigned char c=record[i];
    if((c<32 && c!='\n') || c>126 || (c=='\n' && i!=n-1)){++format_errors;return;}}
  // Header keys are repeated on EVERY fragment, including slow records.
  char prefix[128]="LL_DRIVE";std::size_t used=8;
  auto metadata=[](const char* t){return std::strncmp(t,"type=",5)==0 ||
      std::strncmp(t,"port=",5)==0 || std::strncmp(t,"seq=",4)==0 || std::strncmp(t,"session=",8)==0 || std::strncmp(t,"ms=",3)==0;};
  for(char* t=record;*t;){char* end=t+std::strcspn(t," \n");const char delimiter=*end;*end=0;
    if(metadata(t)){const auto len=std::strlen(t);if(used+1+len>=sizeof(prefix)){++format_errors;return;}
      prefix[used++]=' ';std::memcpy(prefix+used,t,len+1);used+=len;}
    *end=delimiter;if(!delimiter)break;t=end+1;
  }
  constexpr std::size_t capacity=192; // Includes newline and terminating NUL.
  char output[capacity];unsigned part=0;std::size_t length=0;
  auto start=[&]{const int k=std::snprintf(output,sizeof(output),"%s part=%u",prefix,++part);
    length=k<0?capacity:static_cast<std::size_t>(k);};
  auto emit=[&]{output[length++]='\n';output[length]=0;
    if(sink_(output,length)!=length)++io_errors;};
  // Validate every token BEFORE emitting any fragment of this logical record.
  for(char* t=record;*t;){char* end=t+std::strcspn(t," \n");const char delimiter=*end;*end=0;
    if(!metadata(t) && std::strcmp(t,"LL_DRIVE")!=0 && std::strlen(t)+used+24>=capacity){++format_errors;return;}
    *end=delimiter;if(!delimiter)break;t=end+1;
  }
  start();if(length>=capacity-2){++format_errors;return;}
  for(char* t=record;*t;){char* end=t+std::strcspn(t," \n");const char delimiter=*end;*end=0;
    if(*t && !metadata(t) && std::strcmp(t,"LL_DRIVE")!=0){const auto len=std::strlen(t);
      if(length+1+len+2>capacity){emit();start();}
      if(length>=capacity-2 || len>capacity-length-3){++format_errors;return;}
      output[length++]=' ';std::memcpy(output+length,t,len);length+=len;
    }
    *end=delimiter;if(!delimiter)break;t=end+1;
  }
  emit();
}
};
}

