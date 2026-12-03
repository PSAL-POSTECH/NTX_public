#ifndef __BASE_NTX_LOG_HH__
#define __BASE_NTX_LOG_HH__

#include <cstdarg>
#include <cstdio>

#include "base/debug.hh"
#include "debug/NtxLog.hh"

namespace gem5
{

// printf of the NIC, NTX, cache and crossbar models: prints only with --debug-flags=NtxLog.
__attribute__((format(printf, 1, 2)))
inline int
ntxLogPrintf(const char *fmt, ...)
{
    if (!debug::NtxLog)
        return 0;
    va_list ap;
    va_start(ap, fmt);
    int n = std::vprintf(fmt, ap);
    va_end(ap);
    return n;
}

} // namespace gem5

#endif // __BASE_NTX_LOG_HH__
