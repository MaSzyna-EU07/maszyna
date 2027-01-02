# Lessons of driving in the cab

A lesson is a file `<name>.lesson.json` beside the scenario `<name>.scn`. It tells the player one command at a time and goes on once the
command is carried out. Without the file the scenario runs as always. A mistake in the file goes to `errors.txt`, with the number of the step
it is in, and the scenario starts without the lesson.

```json
{
  "prepared": true,
  "steps": [
    {
      "text": { "en": "Stop before the W4", "pl": "Zatrzymaj się przed W4" },
      "command": "trainbrakeservice",
      "control": "brakectrl:",
      "done": [ { "measure": "speed", "max": 0.1 }, { "measure": "distance", "to": [-1.8, 0.5, 1200], "min": 0, "max": 30 } ],
      "once": true,
      "corrections": [
        { "text": { "en": "Too early: let the brakes go" }, "command": "trainbrakerelease", "when": { "measure": "speed", "max": 0.1 } }
      ]
    }
  ],
  "mistakes": [
    { "text": { "en": "You passed the W4" }, "when": { "measure": "distance", "to": [-1.8, 0.5, 1200], "max": -1 } }
  ],
  "end": { "en": "The train stands at the platform." }
}
```

## The file

| Field | Meaning |
| --- | --- |
| `steps` | The commands in their order, at least one. |
| `prepared` | `true`: the AI driver starts the engine first, and the player gets the controls once it runs and the brake pipe is full, after 3 minutes at the latest. Meanwhile the bar says that the locomotive is being started. |
| `mistakes` | What ends the lesson as not completed. Each has a `text`, told then, and `when`, its conditions. It counts until the last step is carried out. |
| `end` | A text told at the end, by the language. |

A text is given by the language (`en`, `pl`, ...); a language which isn't there gets the English one. In `end` and in the text of a mistake the
name of a command in braces, `{trainbrakeservice}`, is replaced by the key the player has for it.

While the player is away from the cab the lesson started in, the bar tells to go back to it in place of the command of the step.

A lesson with `prepared` or `mistakes` isn't given in a game loaded from a save: what has been carried out isn't kept in it.

## A step

| Field | Meaning |
| --- | --- |
| `text` | The command. |
| `done` | The conditions of the step being carried out. |
| `command` | The command of the game whose key is shown. |
| `control` | The element of the cab to point at, by its name in the `.mmd` file. |
| `parts` | The submodels to glow in place of the ones of the element, the handle of a valve, say. |
| `cover` | A flap over the element, pointed at until it is open. |
| `view` | From where the element is seen: the way of the eye to the right, up and forward, in metres. |
| `once` | `true`: once carried out it stays so. Otherwise the lesson goes back to a step which came undone. |
| `guard` | `true`: the step comes only when something goes wrong, the alerter, say. It has no number and isn't counted. |
| `corrections` | What to tell in place of the command while something else is needed. The first one whose `when` holds is shown. It has the `text`, `command`, `control`, `parts` and `cover` of a step. |

## Conditions

`done` and `when` are one condition or a list of them, which then have to hold all at once. A condition has one of:

- `hint`: a hint of the driver that is met, by its name in `application/driverhints_def.h`, with `parameter` where it takes a number.
- `memcell`: a memory cell of the scenery whose first value is between `min` and `max`. The cell of a signal has the speed it allows there: 0
  is stop, -1 no limit. A name the scenery doesn't have is a mistake in the file, except with `world.regions yes`: the cell may then be in
  a region not loaded yet, and its condition doesn't hold until it is.
- `measure`: a value between `min` and `max`, either of which may be left out.

| Measure | Value |
| --- | --- |
| `voltage` | in the catenary [kV] |
| `brakepipe`, `brakecylinder`, `mainreservoir`, `pantographs` | pressure [bar] |
| `speed` | [km/h] |
| `mastercontroller` | position of the master controller |
| `trainbrake` | position of the handle of the train brake |
| `linecontactors` | 1 when closed, else 0 |
| `converter`, `compressor` | 1 when switched on, else 0 |
| `converterrelay` | 1 when the overload relay of the converter has tripped, else 0 |
| `distance` | from the head of the train to the place `to`, three numbers in the system of the scenery [m]; negative once the place is behind. The head stays the one of the cab the lesson started in |
