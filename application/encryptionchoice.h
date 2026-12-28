/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// what the player says to a connection without encryption (ws://), beside the password: a server in the local network or in a VPN has
// no domain and so no certificate. a server given as wss:// is never connected to without one
class encryption_choice
{
  public:
	encryption_choice();
	void Draw();
	// whether the password may be sent
	bool Agreed() const;

  private:
	bool accepted;
};
