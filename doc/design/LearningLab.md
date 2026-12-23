---
title: "Learning Lab Design"
type: design
status: draft
version: 0.1.0
component: "tool-learning-lab"
date: 2026-12-23
---

| Field     | Value               |
|-----------|---------------------|
| Title     | Learning Lab Design |
| Type      | design              |
| Status    | draft               |
| Version   | 0.1.0               |
| Component | tool-learning-lab   |
| Date      | 2026-12-23          |

> **Implementation-blind document**: it describes behaviour, structure and responsibilities, not code.

---

## Responsibilities

**Is responsible for:**

- Teaching one mathematical claim per lesson, with a 3D scene that the learner controls
- Teaching what a claim is: axiom, definition, proposition, lemma, theorem, corollary and proof
- Making the learner commit to a prediction before the controls unlock
- Judging each prediction in plain words, with numbers that the toolbox algorithms compute
- Letting the learner break one hypothesis and see what the claim no longer guarantees
- Bringing wrong predictions back later with new numbers
- Closing each track with one problem that needs every lesson of the track
- Keeping the learner's progress on the learner's own machine
- Shipping as an installer for Windows and for Debian-based Linux

---

## Component Details

### Part A — The learner

The learner is an engineer who has not used engineering mathematics for a long time. The learner's base in
mathematics and logic is weak.

| The app assumes                          | The app teaches                                        |
|------------------------------------------|--------------------------------------------------------|
| School algebra and the idea of a graph   | Every symbol, at its first use                         |
| Points and directions in a room          | Vectors, matrices and what they do to space            |
| Ordinary "if … then" sentences           | What "if … then" does and does not promise             |
| No programming                           | The library calls, in a panel that starts closed       |

### Part B — The lesson

Every lesson has the same seven steps. A lesson teaches exactly one claim.

| Step       | The learner                                         | The app                                                     |
|------------|-----------------------------------------------------|-------------------------------------------------------------|
| 1. Claim   | Reads one sentence, then the same claim in symbols  | Labels its kind and lists its hypotheses and conclusion     |
| 2. Predict | Picks an answer                                     | Keeps every control locked, except the camera               |
| 3. Test    | Moves the scene                                     | Unlocks the controls and gives the verdict                  |
| 4. Break   | Switches one hypothesis off                         | Shows a case where the conclusion fails                     |
| 5. Prove   | Opens the proof sketch, or goes on                  | Names the hypothesis or earlier result behind each line     |
| 6. Keep    | Reads one sentence to remember                      | Shows an embedded use, the algorithm page and the code      |
| 7. Check   | Answers one new question                            | Gives the verdict and marks the lesson as complete          |

The proof step is the only optional step.

**Rules for the logic:**

- The test step shows examples. The app says so in every lesson: "Examples do not prove a claim. The proof does."
- A broken hypothesis removes the guarantee. It does not make the conclusion always false.
  The app shows one failing case and says "The claim no longer promises this".
- One failing case is enough to reject an "every" claim. The app calls it a counterexample.
- The proof is a sketch, and the app labels it as a sketch.

**Rules for the prediction:**

- There is no "I do not know" answer. The app says: "Guess. A wrong guess is useful."
- Each wrong answer represents one named misconception. "None of these" is never an answer.
- A prediction is final. The learner can leave a lesson, but cannot change an answer.

### Part C — The voice

The app is assertive. It states, instructs and judges.

| Rule                                                | The app writes                                    | The app never writes                    |
|-----------------------------------------------------|---------------------------------------------------|-----------------------------------------|
| State facts without hedges                          | "The volume does not change."                     | "The volume might stay the same."       |
| Give orders, not invitations                        | "Drag the arrow to the red corner."               | "Feel free to explore the arrow."       |
| Start each verdict with "Right." or "Wrong."        | "Wrong. You judged by the longest edge."          | "Not quite!" or "Almost there!"         |
| Name the misconception, then show the number        | "The volume factor is 2 × 1 × 0.5 = 1."           | "Let us look at this again."            |
| Judge the answer, never the person                  | "This answer ignores the thin axis."              | "You are not good at this yet."         |
| Do not praise a correct answer                      | "Right. The factors cancel."                      | "Amazing work!"                         |
| Say what is not known or not shown                  | "The scene shows one case. It proves nothing."    | "As you can see, it is always true."    |

All lessons are open. The app still gives a recommended order and says when the learner ignores it:
"This lesson uses Determinant. You have not done Determinant."

### Part D — The curriculum

The app installs with two tracks. The *control* and *signals* tracks follow, and use the same lesson contract.

**Track 1 — Foundations.** How mathematical statements work.

| Lesson                    | Kind                 | Claim                                                                                | Hypothesis to break                  | What the broken scene shows                             |
|---------------------------|----------------------|--------------------------------------------------------------------------------------|--------------------------------------|---------------------------------------------------------|
| F1 If … then              | Proposition          | If a point is in the ball, it is in the box                                          | The ball fits in the box             | A point in the ball and outside the box                 |
| F2 Every and some         | Proposition          | Every point of the box is in the ball                                                | The ball reaches the box corners     | One corner outside the ball: a counterexample           |
| F3 Axioms and definitions | Axioms, definition   | A plane through the origin is a vector space of its own                              | The plane contains the origin        | Two arrows on the plane whose sum leaves the plane      |
| F4 Theorem to corollary   | Theorem, corollary   | (u·v)² ≤ (u·u)(v·v), so one side of a triangle is never longer than the other two    | Every axis counts as positive        | One axis counts as negative, and the inequality fails   |
| F5 Three ways to prove    | Lemma                | If two different recipes reach the same point, a recipe that is not all zero reaches zero | The two recipes are different    | The closed loop shrinks to nothing                      |

F1 also shows three neighbours of the claim: the converse, the inverse and the contrapositive. Only the
contrapositive is always equivalent to the claim. F5 proves its one claim directly, by contrapositive and by contradiction.
A *recipe* is the app's word for a set of weights in a linear combination. F5 introduces the formal term.

**Track 1 final problem.** The app states a false claim: "Any three arrows reach every point in space." The learner:

1. rewrites it as "if … then"
2. finds a counterexample
3. names the axiom or definition that the arrows still obey
4. states the missing hypothesis, which is linear independence
5. orders the lines of the proof

**Track 2 — Matrices.** What a matrix does to space.

| Lesson                      | Kind        | Claim                                                                                   | Hypothesis to break             | What the broken scene shows                                    |
|-----------------------------|-------------|-----------------------------------------------------------------------------------------|---------------------------------|----------------------------------------------------------------|
| M1 A matrix moves space     | Theorem     | The images of three basis arrows decide the image of every arrow                        | The map is linear               | A shift: the three images predict the wrong point              |
| M2 Order matters            | Proposition | Two turns about the same axis give the same result in either order                      | The axis is the same            | Two boxes that end in different positions                      |
| M3 Determinant              | Theorem     | A map scales the volume of every solid by the same factor, the size of its determinant  | The map is linear               | A bend: two equal cubes get different volumes                  |
| M4 Rank and null space      | Theorem     | Dimensions kept plus dimensions lost equals three                                       | The map is linear               | A fold: two arrows share an image, but none is lost to zero    |
| M5 Solving equations        | Theorem     | Three planes meet in exactly one point, for every right-hand side                       | The determinant is not zero     | Parallel planes: no common point, or a whole line              |
| M6 Projection               | Theorem     | The foot of the perpendicular is the closest point of the plane                         | The error is perpendicular      | A slanted drop that lands farther away                         |
| M7 Eigenvectors             | Theorem     | A symmetric matrix has three perpendicular directions that it only stretches            | The matrix is symmetric         | A turn: only its axis keeps its direction                      |
| M8 Turn, stretch, turn      | Theorem     | For every matrix, some three perpendicular arrows stay perpendicular                    | "Some" becomes "every"          | Other perpendicular arrows that do not stay perpendicular      |
| M9 Conditioning             | Theorem     | The condition number limits how much a relative input error grows                       | The matrix has an inverse       | A flattened map: no limit exists                               |

M2 also shows two half turns about perpendicular axes. They give the same result in either order. The axis
hypothesis is therefore sufficient and not necessary, and the lesson says so. M8 counts a zero arrow as
perpendicular to every arrow, because a matrix can flatten a direction to zero.

**Track 2 final problem.** A three-axis sensor has crooked axes, and one axis is reversed. The learner recovers the
true vector from known poses. Each step needs one lesson:

| Step                                                     | Lesson |
|----------------------------------------------------------|--------|
| Read the crooked axes as the columns of a matrix         | M1     |
| Put the mounting turn and the sensor in the right order  | M2     |
| Find the reversed axis from the sign of the determinant  | M3     |
| Reject a set of poses that lies in one plane             | M4     |
| Undo the matrix                                          | M5     |
| Fit the matrix to noisy poses                            | M6     |
| Find the direction with the most remaining error         | M7     |
| Separate the turn of the sensor from its stretch         | M8     |
| Choose the pose set that amplifies noise least           | M9     |

**Algorithms behind the lessons:**

| Need                                         | Algorithm pages                                                                                                                       |
|----------------------------------------------|---------------------------------------------------------------------------------------------------------------------------------------|
| Products and turns                           | [Matrix operations](../math/MatrixOperations.md), [Quaternion](../math/Quaternion.md)                                                 |
| Determinant, solving and inverse             | [LU decomposition](../solvers/LuDecomposition.md), [Gaussian elimination](../solvers/GaussianElimination.md)                          |
| Rank, null space and M8                      | [Singular value decomposition](../solvers/SingularValueDecomposition.md)                                                              |
| Projection and fitting                       | [QR decomposition](../solvers/QrDecomposition.md)                                                                                     |
| Eigenvectors of a symmetric matrix           | [Jacobi eigen solver](../solvers/JacobiEigenSolver.md)                                                                                |
| Real eigenvectors of any other matrix        | [Durand-Kerner](../solvers/DurandKerner.md) for the values, then the null space from the singular value decomposition                 |
| Conditioning                                 | [Condition number](../solvers/ConditionNumber.md)                                                                                     |

### Part E — One lesson in full: M3 Determinant

This example fixes the tone and the level of detail.

| Step    | Text on the screen                                                                                                                                              |
|---------|-----------------------------------------------------------------------------------------------------------------------------------------------------------------|
| Claim   | "**Theorem.** If a map is linear, it scales the volume of every solid by the same factor. That factor is the size of the determinant."                          |
| Predict | "This matrix doubles x, then adds y to it. It keeps y and halves z. What happens to the volume of the box?" *It grows. It stays the same. It shrinks.*                      |
| Verdict | "Wrong. You judged by the longest edge. The volume factor is 2 × 1 × 0.5 = 1. Adding y slants the box and changes no volume." *(for "It grows")*                                        |
| Test    | "Make the box flat without a zero on the diagonal. Read the determinant when it is flat."                                                     |
| Break   | "Switch 'linear' off. The map now bends. Two equal cubes get the factors 0.5 and 1.5. No single number describes this map."                                      |
| Prove   | "1. Cut the solid into small cubes. 2. Linear: each cube gets the same factor. 3. Add the cubes. The factor comes out of the sum."                              |
| Keep    | "The determinant is the volume factor. Zero means that the map destroys a dimension. Negative means that it turns space inside out."                            |
| Check   | A new matrix with a negative determinant. The question asks for the volume factor and for the orientation.                                                      |

The matrix of the prediction has the rows (2, 1, 0), (0, 1, 0) and (0, 0, 0.5).

### Part F — The scene

The scene uses one visual language in every lesson:

| Element                | Look                                      |
|------------------------|-------------------------------------------|
| x, y and z axes        | Red, green and blue, with letters         |
| Input arrow or solid   | Grey, thin, wire outline                  |
| Output arrow or solid  | Solid colour, thick, labelled             |
| Counterexample         | Red marker with the word "Counterexample" |
| Broken hypothesis      | Banner that names the hypothesis          |

- Colour is never the only signal. Every meaning also has a shape, a label or a word.
- The learner orbits, pans and zooms at any time, also while the controls are locked.
- An animation between two maps shows the change of the numbers. The app says that the path is not part of the claim.
- A setting turns animations off. The scene then jumps to the end state.
- Each scene has a named start view, and one key returns to it.

The window has one fixed layout:

```text
+----------------------+------------------------------------+------------------+
| Lessons              |                                    | Controls         |
|  Foundations   3/5   |                                    |  (locked until   |
|  Matrices      0/9   |             3D scene               |   the prediction)|
|  Reviews due   2     |                                    |                  |
|----------------------|                                    | Hypotheses       |
| Step 2 of 7: Predict |                                    |  [x] linear      |
| Claim and question   |                                    |                  |
| ( ) Answer A         |                                    | Live numbers     |
| ( ) Answer B         |                                    |  determinant 1.0 |
| [ Commit ]           |                                    | > Show the code  |
+----------------------+------------------------------------+------------------+
```

### Part G — The verdict

The app computes each correct answer when it asks the question. A lesson text never contains a hand-written result.

- Generated numbers come from a range that the lesson defines, and from a stored seed. The same seed gives the same question.
- Each question defines a margin around its decision boundary. The app rejects and redraws numbers inside the margin.
  A learner therefore never fails because of rounding.
- After 20 rejected draws the app uses a fixed set of numbers that the lesson supplies.
- An algorithm can report a failure. The app then redraws. It never shows a verdict from a failed computation.

### Part H — Review

Every wrong prediction, and every wrong check answer, enters the review queue.

| Event                                  | Effect                                                            |
|----------------------------------------|-------------------------------------------------------------------|
| A wrong answer enters the queue        | The claim is due after 1 day                                      |
| A right review answer                  | The interval grows: 1, 3, 7, then 21 days                         |
| A wrong review answer                  | The interval returns to 1 day                                     |
| A right answer at 21 days              | The claim leaves the queue                                        |
| The same claim goes wrong again        | One entry per claim: the interval returns to 1 day                |

- A review asks for the same claim with new numbers. A review never repeats the numbers of the previous attempt.
- At start-up the app says what is due: "Two claims are due. Do them first." The learner can continue without them.
- The final problem of a track opens when all lessons of the track are complete.

### Part I — Progress

- The app stores progress after each committed answer, so a crash loses no answer.
- A save replaces the old record only after the new record is complete.
- The app sets an unreadable record aside, starts with empty progress and tells the learner where the old record is.
- An older app version does not change a record from a newer version. It says so and runs without saving.
- The learner can export, import and erase all progress.
- The app sends no progress, usage or personal data anywhere.

### Part J — Start-up, faults and updates

- The app opens its log before anything else, and logs each start-up step.
- A crash leaves a fatal log entry, and a crash dump on Windows. A menu item opens the log folder.
- The safe-start option ignores the saved window layout and progress, and does not erase them.
- The app checks for a new release at start-up. An option turns the check off. The app works fully without a network.
- The app installs an update only after the learner agrees and the download passes its integrity check.

---

## Interfaces

### Provided

| Interface          | Purpose                                           | Contract                                                                                      |
|--------------------|---------------------------------------------------|-----------------------------------------------------------------------------------------------|
| Lesson window      | Runs one lesson at a time                         | Controls stay locked until the learner commits. The camera is never locked.                   |
| Review session     | Asks the claims that are due                      | Oldest due date first. The learner can stop after any answer.                                 |
| Progress export    | Moves progress to another machine                 | An import replaces all progress, and asks first.                                              |
| Safe-start option  | Starts without saved state                        | Does not change the saved state.                                                              |
| Lesson contract    | Lets a new lesson or track join the app           | A lesson that lacks one item of the *Data Model* does not pass its tests.                     |

### Required

| Interface            | Purpose                                         | Contract                                                                                        |
|----------------------|-------------------------------------------------|-------------------------------------------------------------------------------------------------|
| Toolbox algorithms   | Compute every number on the screen              | They report when they do not reach a result. The app then shows no verdict.                              |
| 3D stage             | Draws the scene and handles the camera          | It draws solids, lines, labels and axes. It has no depth buffer.                                |
| Form and window      | Draw the controls and the pages                 | They keep values and appearance apart, so lessons are testable without a display.               |
| Update service       | Finds, verifies and starts an installer         | It accepts only a file with a matching digest.                                                  |
| Algorithm pages      | Give the full theory behind a lesson            | The app opens them in the browser. A lesson never copies them.                                  |
| System clock         | Decides which reviews are due                   | If the clock moves back, due dates do not change.                                               |

---

## Data Model

| Entity          | Field              | Content                                                       | Notes                                              |
|-----------------|--------------------|---------------------------------------------------------------|----------------------------------------------------|
| Lesson          | Identity           | Stable short name, track and place in the track               | Never reused for another lesson                    |
| Lesson          | Claim              | Kind, hypotheses, conclusion, plain sentence, symbols         | Exactly one claim                                  |
| Lesson          | Needs              | Earlier lessons that it uses                                  | No cycles                                          |
| Lesson          | Scene              | Objects, controls, start view                                 | Within the face budget                             |
| Lesson          | Break              | One hypothesis, and a case that fails without it              | The failing case is tested                         |
| Lesson          | Proof sketch       | Ordered lines, each with its reason                           | The reason is a hypothesis or an earlier result    |
| Lesson          | Keep               | One sentence, embedded use, algorithm page, code extract      | The build compiles and runs the code extract       |
| Question        | Answers            | One right answer and two to four wrong answers                | Each wrong answer names its misconception          |
| Question        | Numbers            | Ranges, margin and a fixed fallback set                       | The fallback set is outside the margin             |
| Attempt         | Result             | Lesson, step, seed, chosen answer, verdict, time              | Written at commit                                  |
| Review entry    | Schedule           | Claim, interval in days, due date                             | At most one entry per claim                        |
| Progress record | Version            | Version of the record layout                                  | A newer version is read-only for an older app      |

---

## State Machine

One lesson:

```mermaid
stateDiagram-v2
    [*] --> Claim
    Claim --> Predict : Claim read
    Predict --> Test : Answer committed
    Test --> Break : Verdict read
    Break --> Prove : Learner opens the proof
    Break --> Keep : Learner goes on
    Prove --> Keep : Proof read
    Keep --> Check : Learner goes on
    Check --> Complete : Answer committed
    Complete --> [*]
```

- The controls are locked in *Claim*, *Predict* and *Check*. They unlock in *Test* and stay unlocked until *Check*.
- A learner who leaves before *Complete* returns to the last step reached. A committed answer stays committed.
- A learner can repeat a complete lesson. The repeat uses new numbers and does not remove the completion.

---

## Sequence Diagrams

One prediction, from question to verdict:

```mermaid
sequenceDiagram
    participant Learner
    participant Lesson
    participant Algorithms
    participant Scene
    participant Progress
    Lesson->>Algorithms: Compute the answer for drawn numbers
    Algorithms-->>Lesson: Result, outside the margin
    Lesson->>Scene: Show the start state, controls locked
    Lesson->>Learner: Ask the question
    Learner->>Lesson: Commit an answer
    Lesson->>Progress: Store the attempt
    opt Answer is wrong
        Lesson->>Progress: Add the claim to the review queue
    end
    Lesson->>Scene: Unlock the controls
    Lesson->>Learner: Verdict, misconception, number
```

---

## Block Diagram

```mermaid
graph LR
    Catalogue[Lesson catalogue] --> Runner[Lesson runner]
    Runner --> Judge[Judge]
    Judge --> Algorithms[Toolbox algorithms]
    Runner --> Scene[Scene builder]
    Scene --> Stage[3D stage]
    Scene --> Algorithms
    Runner --> Progress[Progress and reviews]
    Progress --> Runner
    Runner --> Window[Window]
    Stage --> Window
    Support[Log, crash, update] --> Window
```

The catalogue, runner, judge, scene builder and progress parts do not depend on the window toolkit. Tests run a
complete lesson without a display.

---

## Constraints & Limitations

| Constraint             | Value / Description                                                                                                                          |
|------------------------|----------------------------------------------------------------------------------------------------------------------------------------------|
| Face budget            | At most 8,000 faces per scene. A scene of 8,192 faces took 10 ms to rebuild and draw, offscreen on a development machine.                    |
| Frame rate             | At least 30 frames per second on a local display. Remote displays have no guarantee.                                                         |
| Crossing surfaces      | The 3D stage sorts faces by distance. Large crossing planes draw in the wrong order. A scene splits each plane into small tiles.              |
| Slanted solids         | The 3D stage shades only turned and stretched solids correctly. A scene applies any other map to the points of the solid.                     |
| Moving surfaces        | The 3D stage cannot change a solid after its creation. A scene rebuilds the solid for each change.                                           |
| Surface colours        | One solid has one colour. A coloured surface is a set of solids.                                                                             |
| Repeated eigenvalues   | The two computed values of a repeated pair can differ slightly, or gain a small imaginary part. The margin keeps these cases out of questions. |
| Precision              | Single precision. Tests compare each answer with an independent double-precision reference.                                                  |
| Dimensions             | Three at most. A picture cannot show more, and the app says when a claim also holds in higher dimensions.                                    |
| Formulas               | Text symbols and number grids only, no typeset formulas. The app ships a font that contains every symbol that it uses.                       |
| Language               | English. All learner text belongs to the lessons, so that a translation does not change behaviour.                                           |
| Platforms              | 64-bit Intel and AMD machines with Windows or a Debian-based Linux. Other systems build from source.                                         |
| Install test           | Each release installs, starts, closes, starts again with saved progress, and uninstalls, on both platforms.                                  |
| Learner profile        | One learner per system account.                                                                                                              |
