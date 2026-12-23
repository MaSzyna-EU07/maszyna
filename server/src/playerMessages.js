/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// What the server tells a player, by the code sent beside the text (`code` and `reason` of a message). The codes stay as they
// are, so that a client can show a text of its own in the language of the player; the text here is for one that doesn't know them.
export const REASONS = Object.freeze({
  // auth_error
  auth_required: 'Wymagana autoryzacja.',
  auth_in_progress: 'Logowanie w toku.',
  too_many_attempts: 'Zbyt wiele prób logowania. Spróbuj za minutę.',
  account_locked: 'Konto tymczasowo zablokowane po błędnych próbach.',
  no_scenery: 'Brak nazwy scenerii.',
  bad_credentials: 'Nieprawidłowy login lub hasło.',
  account_blocked: 'Konto zablokowane na kilka minut za niemożliwe ruchy pociągu.',
  server_full: 'Serwer osiągnął limit graczy.',
  too_many_rooms: 'Serwer osiągnął limit aktywnych pokoi.',
  room_full: 'Pokój tej scenerii jest pełny.',
  // kicked
  other_login: 'Zalogowano ponownie z innego połączenia.',
  impossible_movement: 'Ruch pociągu nie zgadza się z jego prędkością (przyspieszony czas albo przenoszenie pociągu).',
  kicked_by_admin: 'Wyrzucony przez administratora.',
  password_changed: 'Hasło konta zostało zmienione przez administratora.',
  account_deleted: 'Konto zostało usunięte przez administratora.',
  // consist_rejected
  vehicles_taken: 'Pojazd zajęty przez innego gracza',
  too_many_vehicles: 'Za dużo pojazdów graczy na tej scenerii.',
  // chat_error
  muted: 'Twoje konto jest wyciszone (mute). Możesz tylko odbierać wiadomości.',
});
