//
// Copyright 2017-2023 Valve Corporation.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//

#pragma once

#include <atomic>
#include <cstdint>

namespace ipl {

// --------------------------------------------------------------------------------------------------------------------
// TripleBuffer<T>
// --------------------------------------------------------------------------------------------------------------------

template <typename T>
class TripleBuffer
{
public:
    static_assert(alignof(T) >= 2, "TripleBuffer tags bit 0 of T*");

    unique_ptr<T>       writeBuffer;
    unique_ptr<T>       readBuffer;

    TripleBuffer() = default;
    TripleBuffer(const TripleBuffer&) = delete;
    TripleBuffer& operator=(const TripleBuffer&) = delete;

    ~TripleBuffer()
    {
        unique_ptr<T>{ pointer(mShare.load()) };
    }

    template <typename... Args>
    void initBuffers(Args&&... args)
    {
        writeBuffer = ipl::make_unique<T>(std::forward<Args>(args)...);
        unique_ptr<T>{ pointer(mShare.exchange(reinterpret_cast<uintptr_t>(ipl::make_unique<T>(std::forward<Args>(args)...).release()))) };
        readBuffer  = ipl::make_unique<T>(std::forward<Args>(args)...);
    }

    // The newest data wins: a commit replaces an unread one. Dropping the new data instead left a reader that had
    // not read for a while (an idle effect) on an older result for good, once the writer had no reason to write again.
    // Lock-free: the shared buffer is one atomic pointer, its low bit set while it holds unread data; each side
    // exchanges its own buffer for it, so neither ever waits for the other (the reader is the audio thread).
    void commitWriteBuffer()
    {
        const auto old = mShare.exchange(reinterpret_cast<uintptr_t>(writeBuffer.release()) | kNew, std::memory_order_acq_rel);
        writeBuffer.reset(pointer(old));
    }

    bool updateReadBuffer()
    {
        if (!(mShare.load(std::memory_order_acquire) & kNew))
            return false;

        const auto old = mShare.exchange(reinterpret_cast<uintptr_t>(readBuffer.release()), std::memory_order_acq_rel);
        readBuffer.reset(pointer(old));
        return true;
    }

private:
    static constexpr uintptr_t kNew = 1;
    static T* pointer(uintptr_t value) { return reinterpret_cast<T*>(value & ~kNew); }

    std::atomic<uintptr_t> mShare{ 0 };
};

}
