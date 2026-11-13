//==============================================================================
/*
    Software License Agreement (BSD License)
    Copyright (c) 2020, AMBF
    (https://github.com/WPI-AIM/ambf)

    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions
    are met:

    * Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.

    * Redistributions in binary form must reproduce the above
    copyright notice, this list of conditions and the following
    disclaimer in the documentation and/or other materials provided
    with the distribution.

    * Neither the name of authors nor the names of its contributors may
    be used to endorse or promote products derived from this software
    without specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
    "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
    FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
    COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
    INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
    BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
    LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
    CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
    LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
    ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
    POSSIBILITY OF SUCH DAMAGE.

    \author    <amunawar@wpi.edu>
    \author    Adnan Munawar
    \version   1.0$
*/
//==============================================================================



#include "afLogger.h"
#include <afMath.h>
#include <iostream>

using namespace ambf;

int main(){

    afMatrix3d mat;
    double r = 1.5;
    double p = -1.5;
    double y = 2.2;

    AF_INFO("Input RPY: [%f, %f, %f] \n", r, p, y);
    mat.setRPY(r, p, y);

    mat.getRPY(r, p, y);

    AF_INFO("Output RPY: [%f, %f, %f] \n", r, p, y);



    afMatrix3d rot(M_PI, 0, M_PI_2);
    afVector3d pos(10, 0, -20);
    afTransform T1(rot, pos);


    afMatrix3d rot2(0, 0, M_PI_2);
    afVector3d pos2(0, 0, 5);
    afTransform T2(rot2, pos2);

    afTransform T3 = T1 * T2;

    AF_INFO("T3 is: ");

    T3.print();

    afTransform T4 = T3 * T3.getInverse();

    AF_INFO("T4 is: ");

    T4.print();

    return 0;
}
