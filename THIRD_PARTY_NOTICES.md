# Third-party notices

The distributable Spark Core JAR embeds the Java wrapper and native binaries
from Libbulletjme 23.2.0. Kotlin for Forge is a required external mod and is not
embedded.

Optional `-articulation` builds additionally include double-precision native
binaries compiled from pinned Libbulletjme 23.2.0 (commit
`f06cb29c87745558de04482e716a4aff7238807d`) with explicitly marked external
patches in `patches/libbulletjme/` plus KaguyaPyCore C++ extensions under
`src/main/native/articulation/`. Upstream source files are not modified in
place, and altered binaries are clearly separated under `natives/articulation/`.

## Libbulletjme / jMonkeyEngine classes

Copyright (c) 2009-2024 jMonkeyEngine contributors. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

- Redistributions of source code must retain the copyright notice, this list
  of conditions and the following disclaimer.
- Redistributions in binary form must reproduce the copyright notice, this
  list of conditions and the following disclaimer in the documentation and/or
  other materials provided with the distribution.
- Neither the name of jMonkeyEngine nor the names of its contributors may be
  used to endorse or promote products derived from this software without
  specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.

## Bullet Physics native library

Copyright (c) 2003-2026 Erwin Coumans and Bullet Physics contributors.

This software is provided "as-is", without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the
use of this software. Permission is granted to anyone to use this software for
any purpose, including commercial applications, and to alter it and
redistribute it freely, subject to these restrictions:

1. The origin of this software must not be misrepresented; you must not claim
   that you wrote the original software.
2. Altered source versions must be plainly marked as such, and must not be
   misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
