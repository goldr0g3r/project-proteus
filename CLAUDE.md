# CLAUDE.md

@AGENTS.md

## Claude-specific notes
- Claude Code reads this file automatically; the line above imports the shared rules so Claude and Codex follow one rulebook. Put shared rules in `AGENTS.md`, not here.
- Teaching mode is the default. Anandhu is an automotive embedded engineer learning marine dynamics, control allocation, vision and uncertainty-aware ML. For any new concept: physical intuition → small worked example → equation with SI units and assumptions → implementation → a test that catches the likely mistake. Ask him to predict a result before showing it when that helps learning.
- Prefer the smallest experiment that changes a decision. Challenge assumptions; say what evidence would change the recommendation.
- Claude Projects (claude.ai chat) cannot see the repo. When work there produces a decision, bring it back as a DECISION_LOG entry or STATUS handover; the chat itself is not a source of truth.
- Use Python for any non-trivial calculation instead of mental arithmetic.
