/*
 * Copyright (C) 2013 The Android Open Source Project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#define LOG_TAG "CameraTraces"

#include "utils/CameraTraces.h"

namespace android {

//Mutex gTracesLock;
//Mutex gSignalLock;

status_t CameraTraces::dump()
{
    //Mutex::Autolock al(gTracesLock);

    int j, nptrs;
    void *buffer[MAX_TRACES];
    char **strings;

    nptrs = backtrace(buffer, MAX_TRACES);

    TRACE_PRINT("backtrace() returned %d addresses\n", nptrs);

    strings = backtrace_symbols(buffer, nptrs);
    if (strings == NULL) {
        perror("backtrace_symbols");
        _exit(EXIT_FAILURE);
    }

    for (j = 0; j < nptrs; j++) {
        TRACE_PRINT("[%02d] %s\n", j, strings[j]);
    }

    free(strings);

    return OK;
}

void CameraTraces::signal_handler(int signo)
{
    TRACE_PRINT("=========>>>catch signal %d <<<=========\n", signo);

    //Mutex::Autolock al(gSignalLock);

    /// Use static flag to avoid being called repeatedly.
    static volatile bool isHandling[SIGALRM + 1] = {false};
    if (true == isHandling[signo]) {
        return;
    }
    isHandling[signo] = true;

    if (SIGINT == signo) {
        _exit(0);
    }

    /// Dump maps
    char buff[64] = {0x00};
    sprintf(buff,"cat /proc/%d/maps | grep '/usr' | grep 'r-xp'", getpid());
    system((const char*) buff);

    /// Dump Trace
    TRACE_PRINT("Dump stack start...\n");
    CameraTraces::dump();
    TRACE_PRINT("Dump stack end...\n");

    _exit(0);
}

status_t CameraTraces::registerSigMonitor()
{
    int sigArray[SIG_MONITOR_SIZE] =
    {
        SIGINT,     // 2
        SIGILL,     // 4
        SIGABRT,    // 6
        SIGBUS,     // 7
        SIGFPE,     // 8
        SIGSEGV,    // 11
        SIGPIPE,    // 13
        SIGALRM,    // 14
    };

    /// Sig stack configure
    static stack_t    sigseg_stack;
    static char       stack_body[STACK_BODY_SIZE];
    sigseg_stack.ss_sp      = stack_body;
    sigseg_stack.ss_flags = SS_ONSTACK;
    sigseg_stack.ss_size  = sizeof(stack_body);
    assert(!sigaltstack(&sigseg_stack, NULL));

    /// Regiser handler of sigaction
    static struct  sigaction sig;
    sig.sa_handler   = CameraTraces::signal_handler;
    sig.sa_flags     = SA_ONSTACK;

    /// Add blocking signals
    /// TODO: still can not block signal SIGSEGV ?
    sigemptyset(&sig.sa_mask);
    for (int i = 0; i < SIG_MONITOR_SIZE; i++) {
        sigaddset(&sig.sa_mask, sigArray[i]);
    }

    /// Register handler for signals
    for (int i = 0; i < SIG_MONITOR_SIZE; i++) {
        if(0 != sigaction(sigArray[i], &sig, NULL)) {
            TRACE_PRINT("monitor signal %d failed \n", sigArray[i]);
        }
    }

    ALOGI("Monitoring...");

    return OK;
}

}; // namespace android
