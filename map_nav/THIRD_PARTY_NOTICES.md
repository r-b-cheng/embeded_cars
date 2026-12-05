# Third-party notices

The original repository modules retain their existing authorship and licenses.
This file does not relicense the whole repository.

## Texas Instruments TivaWare

Firmware links the TI driver library, revision 2.2.0.295. CI obtains the mirror
`float32/tivaware` at commit `de9db41509e1cc8e13099d4f3000b176c0246d97`.
The SDK is not copied into this repository. Driver source files retain their
individual copyright year ranges (2005–2020 for the I2C driver shown below).
The same license conditions apply to the linked TI driver library files.

```text

i2c.c - Driver for Inter-IC (I2C) bus block.

Copyright (c) 2005-2020 Texas Instruments Incorporated.  All rights reserved.
Software License Agreement

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

Redistributions of source code must retain the above copyright
notice, this list of conditions and the following disclaimer.

Redistributions in binary form must reproduce the above copyright
notice, this list of conditions and the following disclaimer in the
documentation and/or other materials provided with the  
distribution.

Neither the name of Texas Instruments Incorporated nor the names of
its contributors may be used to endorse or promote products derived
from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

```

## Toolchain and test-only dependencies

Firmware also links Arm GNU runtime/newlib-nano/libm. The build artifact includes
Debian package copyright/license notices for gcc-arm-none-eabi, libnewlib-dev
and libnewlib-arm-none-eabi under `licenses/`; preserve these with redistributed
firmware. The compiler and TI SDK themselves are not part of the delivery ZIP.

Unicorn 2.1.3 (GPL-2.0), Capstone 5.0.6 (BSD), pyelftools 0.32 (public domain),
NumPy, Shapely and the repository simulator are used only by host validation.
They are installed as external packages and are not linked into MCU firmware
or the Android APK. Android framework/build tools are external SDK dependencies.
No third-party font files, credentials or personal keystores are distributed.
