/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
MaSzyna EU07 - SPKS
Friction coefficient.
Copyright (C) 2007-2013 Maciej Cierniak
*/

#include "stdafx.h"
#include "physics/friction.h"

double TFricMat::GetFC(double N, double Vel)
{
    return 1;
}

double TP10Bg::GetFC(double N, double Vel)
{
    double const slowdown{exp(-Vel * 1.0 / 25.7)}; // computed once, used twice
    return exp(-0.022 * N) * (0.19 - 0.095 * slowdown) +
            0.384 * slowdown - 0.028;
}

double TP10Bgu::GetFC(double N, double Vel)
{
    double const slowdown{exp(-Vel * 1.0 / 25.7)}; // computed once, used twice
    return exp(-0.017 * N) * (0.18 - 0.09 * slowdown) +
            0.381 * slowdown - 0.022;
}

double TP10yBg::GetFC(double N, double Vel)
{
    double A;
    double C;
    double u0;
    double V0;

    A = 2.135 * exp(-0.03726 * N) - 0.5;
    C = 0.353 - A * 0.029;
    u0 = 0.41 - C;
    V0 = 25.7 + 20 * A;
    return u0 + C * exp(-Vel * 1.0 / V0);
}

double TP10yBgu::GetFC(double N, double Vel)
{
    double A;
    double C;
    double u0;
    double V0;

    A = 1.68 * exp(-0.02735 * N) - 0.5;
    C = 0.353 - A * 0.044;
    u0 = 0.41 - C;
    V0 = 25.7 + 21 * A;
    return u0 + C * exp(-Vel * 1.0 / V0);
}

double TP10::GetFC(double N, double Vel)
{
    return
        0.60 * ((1.6 * N + 100) * 1.0 / (8.0 * N + 100)) * ((Vel + 100) * 1.0 / (5 * Vel + 100));
}

double TFR513::GetFC(double N, double Vel)
{
    return 0.3 - Vel * 0.00081;
}

double TCosid::GetFC(double N, double Vel)
{
    return 0.27;
}

double TDisk1::GetFC(double N, double Vel)
{
    return 0.2375 + 0.000885 * N - 0.000345 * N * N;
}

double TDisk2::GetFC(double N, double Vel)
{
    return 0.27;
}

double TFR510::GetFC(double N, double Vel)
{
    return 0.15;
}

//END
