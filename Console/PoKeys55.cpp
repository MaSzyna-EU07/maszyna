/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "PoKeys55.h"
#include <setupapi.h>
#include "utilities/utilities.h"

//---------------------------------------------------------------------------
// HIDscaner: http://forum.simflight.com/topic/68257-latest-lua-package-for-fsuipc-and-wideclient/
//#define MY_DEVICE_ID  "Vid_04d8&Pid_003F"
//#define MY_DEVICE_ID  "Vid_1dc3&Pid_1001&Rev_1000&MI_01"
// HID\Vid_1dc3&Pid_1001&Rev_1000&MI_01 - MI_01 is the communication interface (00 - joystick,
// 02 - keyboard)

HANDLE WriteHandle = INVALID_HANDLE_VALUE;
HANDLE ReadHandle = INVALID_HANDLE_VALUE;
// GUID InterfaceClassGuid={0x4d1e55b2,0xf16f,0x11cf,0x88,0xcb,0x00,0x11,0x11,0x00,0x00,0x30};
//{4d1e55b2-f16f-11cf-88cb-001111000030}

TPoKeys55::TPoKeys55()
{
    cRequest = 0;
    iPWMbits = 1;
    iPhase = 0;
    iLastCommand = 0;
    fAnalog[0] = fAnalog[1] = fAnalog[2] = fAnalog[3] = fAnalog[4] = fAnalog[5] = fAnalog[6] = -1.0;
    iPWM[0] = iPWM[1] = iPWM[2] = iPWM[3] = iPWM[4] = iPWM[5] = iPWM[6] = 0;
    iPWM[7] = 4096;
	iInputs[0] = 0; // are they normally high?
    iRepeats = 0;
    bNoError = true;
};
//---------------------------------------------------------------------------
TPoKeys55::~TPoKeys55()
{
    Close();
};
//---------------------------------------------------------------------------
void TPoKeys55::Close()
{ // closes the connection
    if (WriteHandle != INVALID_HANDLE_VALUE)
        CloseHandle(WriteHandle);
    WriteHandle = INVALID_HANDLE_VALUE;
    if (ReadHandle != INVALID_HANDLE_VALUE)
        CloseHandle(ReadHandle);
    ReadHandle = INVALID_HANDLE_VALUE;
};
//---------------------------------------------------------------------------
bool TPoKeys55::Connect()
{ // to be cleaned of the unneeded variables and messages
    Close();
    GUID InterfaceClassGuid = {0x4d1e55b2, 0xf16f, 0x11cf, 0x88, 0xcb, 0x00,
                               0x11,       0x11,   0x00,   0x00, 0x30}; // the same for all HID devices
    HDEVINFO DeviceInfoTable;
    PSP_DEVICE_INTERFACE_DATA InterfaceDataStructure = new SP_DEVICE_INTERFACE_DATA;
    PSP_DEVICE_INTERFACE_DETAIL_DATA DetailedInterfaceDataStructure =
        new SP_DEVICE_INTERFACE_DETAIL_DATA;
    SP_DEVINFO_DATA DevInfoData;
    DWORD InterfaceIndex = 0;
    // DWORD StatusLastError=0;
    DWORD dwRegType;
    DWORD dwRegSize;
    DWORD StructureSize = 0;
    bool MatchFound;
    DWORD ErrorStatus;
    std::string DeviceIDFromRegistry;
    std::string DeviceIDToFind = "Vid_1dc3&Pid_1001&Rev_1000&MI_01";
    // First populate a list of plugged in devices (by specifying "DIGCF_PRESENT"), which are of the
    // specified class GUID.
    DeviceInfoTable =
        SetupDiGetClassDevs(&InterfaceClassGuid, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    // Now look through the list we just populated.  We are trying to see if any of them match our
    // device.
    while (true)
    {
        InterfaceDataStructure->cbSize = sizeof(SP_DEVICE_INTERFACE_DATA);
        if (SetupDiEnumDeviceInterfaces(DeviceInfoTable, nullptr, &InterfaceClassGuid, InterfaceIndex,
                                        InterfaceDataStructure))
        {
            ErrorStatus = GetLastError();
            if (ERROR_NO_MORE_ITEMS == ErrorStatus) // Did we reach the end of the list of matching
            // devices in the DeviceInfoTable?
            { // Cound not find the device. Must not have been attached.
                SetupDiDestroyDeviceInfoList(
                    DeviceInfoTable); // Clean up the old structure we no longer need.
                return false;
            }
        }
        else // Else some other kind of unknown error ocurred...
        {
            ErrorStatus = GetLastError();
            SetupDiDestroyDeviceInfoList(
                DeviceInfoTable); // Clean up the old structure we no longer need.
            return false;
        }
        // Now retrieve the hardware ID from the registry. The hardware ID contains the VID and PID,
        // which we will then
        // check to see if it is the correct device or not.
        // Initialize an appropriate SP_DEVINFO_DATA structure. We need this structure for
        // SetupDiGetDeviceRegistryProperty().
        DevInfoData.cbSize = sizeof(SP_DEVINFO_DATA);
        SetupDiEnumDeviceInfo(DeviceInfoTable, InterfaceIndex, &DevInfoData);
        // First query for the size of the hardware ID, so we can know how big a buffer to allocate
        // for the data.
        SetupDiGetDeviceRegistryProperty(DeviceInfoTable, &DevInfoData, SPDRP_HARDWAREID,
                                         &dwRegType, nullptr, 0, &dwRegSize);
        // Allocate a buffer for the hardware ID, with a zero after it in case the registry gives none
        std::vector<BYTE> PropertyValueBuffer( dwRegSize + 1 );
        // Retrieve the hardware IDs for the current device we are looking at. PropertyValueBuffer
        // gets filled with a
        // REG_MULTI_SZ (array of null terminated strings). To find a device,we only care about the
        // very first string in the
        // buffer,which will be the "device ID". The device ID is a string which contains the VID
        // and PID,in the example
        // format "Vid_04d8&Pid_003f".
        SetupDiGetDeviceRegistryProperty(DeviceInfoTable, &DevInfoData, SPDRP_HARDWAREID,
                                         &dwRegType, PropertyValueBuffer.data(), dwRegSize, nullptr);
        // Now check if the first string in the hardware ID matches the device ID of my USB device.
        // ListBox1->Items->Add((char*)PropertyValueBuffer);
        DeviceIDFromRegistry = reinterpret_cast<char const *>(PropertyValueBuffer.data());
        // Convert both strings to lower case.  This makes the code more robust/portable across OS
        // Versions
        DeviceIDFromRegistry = ToLower( DeviceIDFromRegistry );
        DeviceIDToFind = ToLower( DeviceIDToFind );
        // Now check if the hardware ID we are looking at contains the correct VID/PID
        MatchFound = contains(DeviceIDFromRegistry, DeviceIDToFind);
        if (MatchFound == true)
        {
            // Device must have been found.  Open read and write handles.  In order to do this,we
            // will need the actual device path first.
            // We can get the path by calling SetupDiGetDeviceInterfaceDetail(),however,we have to
            // call this function twice:  The first
            // time to get the size of the required structure/buffer to hold the detailed interface
            // data,then a second time to actually
            // get the structure (after we have allocated enough memory for the structure.)
            DetailedInterfaceDataStructure->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA);
            // First call populates "StructureSize" with the correct value
            SetupDiGetDeviceInterfaceDetail(DeviceInfoTable, InterfaceDataStructure, nullptr, 0,
                                            &StructureSize, nullptr);
            DetailedInterfaceDataStructure =
                (PSP_DEVICE_INTERFACE_DETAIL_DATA)malloc(StructureSize); // Allocate enough memory
            if (DetailedInterfaceDataStructure == nullptr) // if null,error,couldn't allocate enough memory
            { // Can't really recover from this situation,just exit instead.
                SetupDiDestroyDeviceInfoList(
                    DeviceInfoTable); // Clean up the old structure we no longer need.
                return false;
            }
            DetailedInterfaceDataStructure->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA);
            // Now call SetupDiGetDeviceInterfaceDetail() a second time to receive the goods.
            SetupDiGetDeviceInterfaceDetail(DeviceInfoTable, InterfaceDataStructure,
                                            DetailedInterfaceDataStructure, StructureSize, nullptr, nullptr);
            // We now have the proper device path,and we can finally open read and write handles to
            // the device.
            // We store the handles in the global variables "WriteHandle" and "ReadHandle",which we
            // will use later to actually communicate.
            WriteHandle = CreateFile(DetailedInterfaceDataStructure->DevicePath, GENERIC_WRITE,
                                     FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, 0);
            ErrorStatus = GetLastError();
            // if (ErrorStatus==ERROR_SUCCESS)
            // ToggleLedBtn->Enabled=true;//Make button no longer greyed out
            ReadHandle = CreateFile(DetailedInterfaceDataStructure->DevicePath, GENERIC_READ,
                                    FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, 0);
            ErrorStatus = GetLastError();
            if (ErrorStatus == ERROR_SUCCESS)
            {
                // GetPushbuttonState->Enabled=true;//Make button no longer greyed out
                // StateLabel->Enabled=true;//Make label no longer greyed out
            }
            SetupDiDestroyDeviceInfoList(
                DeviceInfoTable); // Clean up the old structure we no longer need.
            iRepeats = 0; // a new set of attempts to connect
            return true;
        }
        InterfaceIndex++;
        // Keep looping until we either find a device with matching VID and PID,or until we run out
        // of items.
    } // end of while(true)
    return false;
}
//---------------------------------------------------------------------------
bool TPoKeys55::Write(unsigned char c, unsigned char b3, unsigned char b4, unsigned char b5)
{
    DWORD BytesWritten = 0;
    OutputBuffer[0] = 0; // The first byte is the "Report ID" and does not get transmitted over the
    // USB bus. Always set=0.
    OutputBuffer[1] = 0xBB; // 0xBB - byte which identifies PoKeys55
    OutputBuffer[2] = iLastCommand = c; // operation: 0x31: block reading of the inputs
    OutputBuffer[3] = b3; // e.g. the number of the pin (1 less than the number on the board)
    OutputBuffer[4] = b4;
    OutputBuffer[5] = b5;
    OutputBuffer[6] = 0;
    OutputBuffer[7] = ++cRequest; // number of the request
    OutputBuffer[8] = 0;
    for (int i = 0; i < 8; ++i)
        OutputBuffer[8] += OutputBuffer[i]; // should 9 to 64 be added too?
    // The basic Windows I/O functions WriteFile() and ReadFile() can be used to read and write to
    // HID class USB devices
    //(once we have the read and write handles to the device, which are obtained with CreateFile()).
    // The following call to WriteFile() sends 64 bytes of data to the USB device.
    WriteFile(WriteHandle, &OutputBuffer, 65, &BytesWritten,
              0); // Blocking function, unless an "overlapped" structure is used
    return BytesWritten == 65;
    // Read(); // reading has to be done otherwise - here it would be too early and nothing would be read
}

//---------------------------------------------------------------------------

bool TPoKeys55::Read()
{
    DWORD BytesRead = 0;
    InputBuffer[0] = 0; // The first byte is the "Report ID" and does not get transmitted over the
    // USB bus.  Always set=0.
    // Now get the response packet from the firmware.
    // The following call to ReadFIle() retrieves 64 bytes of data from the USB device.
    ReadFile(ReadHandle, &InputBuffer, 65, &BytesRead,
             0); // Blocking function,unless an "overlapped" structure is used
    // InputPacketBuffer[0] is the report ID, which we don't care about.
    // InputPacketBuffer[1] is an echo back of the command.
    // InputPacketBuffer[2] contains the I/O port pin value for the pushbutton.
    return BytesRead == 65 ? InputBuffer[7] == cRequest : false;
}
//---------------------------------------------------------------------------
bool TPoKeys55::ReadLoop(int i)
{ // tries to read (i) times
    do
    {
        if (Read())
            return true;
        Sleep(1); // wait a little for the response
    } while (--i);
    return false;
}
//---------------------------------------------------------------------------
std::string TPoKeys55::Version()
{ // returns the version; slow, as it waits for the response
    if (!WriteHandle)
        return "";
    Write(0x00, 0); // 0x00 - Read serial number, version
    if (ReadLoop(10))
    { // 3: serial MSB; 4: serial LSB; 5: software version (v(1+[4-7]).([0-3])); 6: revision number
        std::string s = "PoKeys55 #" + std::to_string((InputBuffer[3] << 8) + InputBuffer[4]);
        s += " v" + std::to_string(1 + (InputBuffer[5] >> 4)) + "." + std::to_string(InputBuffer[5] & 15) +
             "." + std::to_string(InputBuffer[6]);
        return s;
    }
    return "";
};

bool TPoKeys55::PWM(int x, float y)
{ // sets the given PWM (@12Mhz: 12000=1ms=1000Hz)
    // iPWM[7]=1024; //1024==85333.3333333333ns=11718.75Hz
    iPWM[x] = int(0.5f + 0x0FFF * y) & 0x0FFF; // 0x0FFF=4095
    return true;
}

bool TPoKeys55::Update(bool pause)
{ // should be called regularly, e.g. once per frame
    if (pause)
    { // special procedure for a pause caused by a lost connection
        iLastCommand = 0; // the connection has been opened anew
        // iPhase=0; // after a single error the pause would go on
    }
    switch (iPhase)
    {
    case 0: // update of the PWM once in a while
        OutputBuffer[9] = 0x3F; // mask of the used PWMs
        *(int *)(OutputBuffer + 10) = iPWM[0]; // PWM1 (pin 22)
        *(int *)(OutputBuffer + 14) = iPWM[1]; // PWM2 (pin 21)
        *(int *)(OutputBuffer + 18) = iPWM[2]; // PWM3 (pin 20)
        *(int *)(OutputBuffer + 22) = iPWM[3]; // PWM4 (pin 19)
        *(int *)(OutputBuffer + 26) = iPWM[4]; // PWM5 (pin 18)
        *(int *)(OutputBuffer + 30) = iPWM[5]; // PWM6 (pin 17)
        *(int *)(OutputBuffer + 34) = iPWM[7]; // PWM period
        if (Write(0xCB, 1)) // send the settings (1 - set, 0 - read)
            iRepeats = 0; // it went well
        ++iPhase; // this phase is done
        break;
    case 1: // analog inputs - the command and the processing of the response
        if (iLastCommand != 0x3A) // setting an indicator light in the meantime can get in the way
            Write(0x3A, 0); // 0x3A - Analog inputs reading – all analog inputs in one command
        else if (Read())
        { // a frame has been received and the number of the request matches
            fAnalog[0] = ((InputBuffer[21] << 8) + InputBuffer[22]) / 4095.0f; // pin 47
            fAnalog[1] = ((InputBuffer[19] << 8) + InputBuffer[20]) / 4095.0f; // pin 46
            fAnalog[2] = ((InputBuffer[17] << 8) + InputBuffer[18]) / 4095.0f; // pin 45
            fAnalog[3] = ((InputBuffer[15] << 8) + InputBuffer[16]) / 4095.0f; // pin 44
            fAnalog[4] = ((InputBuffer[13] << 8) + InputBuffer[14]) / 4095.0f; // pin 43
            fAnalog[5] = ((InputBuffer[11] << 8) + InputBuffer[12]) / 4095.0f; // pin 42
            fAnalog[6] = ((InputBuffer[9] << 8) + InputBuffer[10]) / 4095.0f; // pin 41
            ++iPhase; // the reading is done, go to the next phase
            iRepeats = 0; // clear the counter of attempts
        }
        else
            ++iRepeats; // counter of failed attempts
        break;
    case 2: // digital inputs - the command and the processing of the response
        if (iLastCommand != 0x31) // setting an indicator light in the meantime can get in the way
            Write(0x31, 0); // 0x31: block reading of the inputs
        else if (Read())
        { // a frame has been received and the number of the request matches
            iInputs[0] = *(int *)(InputBuffer + 3); // read 32 bits
            iPhase = 3; // the reading is done, go to the next phase
            iRepeats = 0; // clear the counter of attempts
        }
        else
            ++iRepeats; // counter of failed attempts
        break;
    case 3: // analog output, 0..4095 mapped to 0..65520 (<<4)
        if (Write(0x41, 43 - 1, iPWM[6] >> 4, iPWM[6] << 4)) // send the settings
            iRepeats = 0; // it went well
        iPhase = 0; // ++iPhase; // this phase is done
        // a confirmation with the code 0x41 should still come
        break;
	default:
        iPhase = 0; // in case it got lost after some change of the code
    }
    if (!iRepeats)
        bNoError = true; // all right
    else if (iRepeats >= 10) // youBy 2014-07: 5 repeats give me a pause twice a
    // second, with 10 it is fine
    { // too many attempts force the next phase
        ++iPhase;
        iRepeats = 1; // a new phase gets new attempts, but not from 0!
        bNoError = false; // report the error
    }
    return bNoError; // true means it works properly
    // should a communication error with PoKeys turn the pause on?
    // only a proper connection clears the counter of attempts
};
