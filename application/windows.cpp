#include "stdafx.h"
#include "input/messaging.h"
#include "utilities/utilities.h"
#include "input/languageguard.h"

extern "C"
{
__declspec(dllexport) DWORD NvOptimusEnablement = 0x00000001;
__declspec(dllexport) DWORD AmdPowerXpressRequestHighPerformance = 0x00000001;
}

HWND Hwnd;
WNDPROC BaseWindowProc;
PCOPYDATASTRUCT copyData;

namespace
{
language_guard languageGuard; // NOSONAR(cpp:S5421): the state of the window procedure, a callback of Windows with no place for it

bool modifierKey(WPARAM const Key)
{
	return Key == VK_SHIFT || Key == VK_CONTROL || Key == VK_MENU || Key == VK_LSHIFT || Key == VK_RSHIFT || Key == VK_LCONTROL || Key == VK_RCONTROL ||
	       Key == VK_LMENU || Key == VK_RMENU;
}

// Ctrl, Alt or Shift held, other than the key which goes down now
bool modifiersHeld(WPARAM const Key)
{
	auto const held = [Key](int const Modifier, int const Left, int const Right) {
		return Key != static_cast<WPARAM>(Modifier) && Key != static_cast<WPARAM>(Left) && Key != static_cast<WPARAM>(Right) && (::GetKeyState(Modifier) & 0x8000) != 0;
	};
	return held(VK_CONTROL, VK_LCONTROL, VK_RCONTROL) || held(VK_MENU, VK_LMENU, VK_RMENU) || held(VK_SHIFT, VK_LSHIFT, VK_RSHIFT);
}
} // namespace

LRESULT APIENTRY WndProc( HWND hWnd, // handle for this window
                         UINT uMsg, // message for this window
                         WPARAM wParam, // additional message information
                         LPARAM lParam) // additional message information
{
    switch( uMsg ) // check for windows messages
    {
        case WM_COPYDATA: {
            // data sent by the controlling program
            copyData = (PCOPYDATASTRUCT)lParam;
            if( copyData->dwData == MAKE_ID4('E', 'U', '0', '7') // signature of the data
             && copyData->lpData != nullptr )
                multiplayer::OnCommandGet( { static_cast<char const *>( copyData->lpData ), copyData->cbData } );
            break;
        }
		case WM_INPUTLANGCHANGEREQUEST: {
			// the language or the layout switched by its hot key (Left Alt+Shift, Ctrl+Shift) after a shortcut with these
			// modifiers is refused: a shortcut doesn't change the language. Alt+Shift pressed alone still switches it
			if ((wParam & (INPUTLANGCHANGE_FORWARD | INPUTLANGCHANGE_BACKWARD)) != 0 && languageGuard.RefusesHotkeySwitch())
				return 0;
			break;
		}
		case WM_SYSKEYDOWN:
			languageGuard.KeyDown(modifierKey(wParam), modifiersHeld(wParam));
			break;
		case WM_KEYDOWN:
		case WM_KEYUP: {
			if (uMsg == WM_KEYDOWN)
				languageGuard.KeyDown(modifierKey(wParam), modifiersHeld(wParam));
			if (wParam == VK_INSERT || wParam == VK_DELETE || wParam == VK_HOME || wParam == VK_END ||
				wParam == VK_PRIOR || wParam == VK_NEXT || wParam == VK_SNAPSHOT)
				lParam &= ~0x1ff0000;
			if (wParam == VK_INSERT)
				lParam |= 0x152 << 16;
			else if (wParam == VK_DELETE)
				lParam |= 0x153 << 16;
			else if (wParam == VK_HOME)
				lParam |= 0x147 << 16;
			else if (wParam == VK_END)
				lParam |= 0x14F << 16;
			else if (wParam == VK_PRIOR)
				lParam |= 0x149 << 16;
			else if (wParam == VK_NEXT)
				lParam |= 0x151 << 16;
			else if (wParam == VK_SNAPSHOT)
				lParam |= 0x137 << 16;
			break;
		}
    }
    // pass all messages to DefWindowProc
    return CallWindowProc( BaseWindowProc, Hwnd, uMsg, wParam, lParam );
};
