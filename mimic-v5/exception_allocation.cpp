// Copyright 2026 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Memory for exceptions, for libexcept, the exception runtime this app uses

#include <libexcept/allocator.hpp>

import std;

// libexcept gets the memory for each thrown exception from this overload.
// The heap is off (see runtime.cpp), so exceptions live in two static slots:
// one for the exception in flight, one for an exception thrown while it is
// alive. 64 bytes holds libexcept's header and any hal::exception.
namespace {
struct exception_slot
{
  alignas(std::max_align_t) std::array<std::byte, 64> bytes;
};
std::array<exception_slot, 2> exception_slots{};
std::uint32_t exception_slots_used = 0;
}  // namespace

void* operator new(std::size_t p_size, std::align_val_t, except::allocation_tag)
{
  auto const free_slot = std::countr_one(exception_slots_used);
  if (p_size > sizeof(exception_slot) or
      free_slot >= static_cast<int>(exception_slots.size())) {
    std::terminate();
  }
  exception_slots_used |= 1U << free_slot;
  return exception_slots[free_slot].bytes.data();
}

void operator delete(void* p_pointer,
                     std::size_t,
                     std::align_val_t,
                     except::allocation_tag)
{
  auto const slot =
    static_cast<exception_slot*>(p_pointer) - exception_slots.data();
  exception_slots_used &= ~(1U << slot);
}
