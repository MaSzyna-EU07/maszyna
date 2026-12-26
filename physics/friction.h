#pragma once
           /*friction coefficients of various materials*/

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


/*
(C) youBy
*/



 

class TFricMat
{
public:
    virtual double GetFC(double N, double Vel); 
  
    virtual ~TFricMat() = default;
};


  
class TP10Bg: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TP10Bgu: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TP10yBg: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TP10yBgu: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TP10: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TFR513: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TFR510: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TCosid: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TDisk1: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};


  
class TDisk2: public TFricMat
    
{
public:
    double GetFC(double N, double Vel) override; 
  
};





//END
