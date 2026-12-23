# Data Examples

"accounts.json"

Stores registered user accounts.

Each entry represents a user account with the following fields:

Field| Type| Description
"id"| string| Unique account identifier (UUID).
"email"| string| Account email address.
"login"| string| Account username.
"passwordHash"| string| Salt and password hash, separated by a colon.
"createdAt"| string| Account creation date (ISO 8601, UTC).
"muted"| boolean| Whether the account is muted.
"role"| string| Account role ("dispatcher" or "driver").

Example

[
  {
    "id": "40526b61-ea6e-40fd-8967-1c8449e8b068",
    "email": "dispatcher@example.com",
    "login": "dispatcher01",
    "passwordHash": "<salt>:<hash>",
    "createdAt": "2026-12-19T12:56:08.432Z",
    "muted": false,
    "role": "dispatcher"
  },
  {
    "id": "db27e152-02b0-4f26-8633-8fb94dfea838",
    "email": "driver@example.com",
    "login": "driver01",
    "passwordHash": "<salt>:<hash>",
    "createdAt": "2026-12-19T12:56:26.049Z",
    "muted": false,
    "role": "driver"
  }
]

"admins.json"

Stores administrator accounts.

Each entry contains the following fields:

Field| Type| Description
"id"| string| Unique administrator identifier (UUID).
"login"| string| Administrator username.
"passwordHash"| string| Salt and password hash, separated by a colon.
"createdAt"| string| Account creation date (ISO 8601, UTC).

Example

[
  {
    "id": "8568a563-1e20-4090-b293-2b9684bc0d95",
    "login": "admin",
    "passwordHash": "<salt>:<hash>",
    "createdAt": "2026-12-19T13:07:13.817Z"
  }
]

Password Hash Format

The "passwordHash" field uses the following format:

<salt>:<hash>

Both components are hexadecimal strings.

Data Files

data/
├── accounts.json
└── admins.json
