## My Research Tools

I use several tools to conduct robotics research:

### 1. **Web Browsing** (Browser Tools)
| Tool | Purpose |
|------|---------|
| `browser_navigate` | Visit any URL |
| `browser_snapshot` | Get page text (accessibility tree) |
| `browser_vision` | Analyze images/screenshots |
| `browser_console` | Check for JS errors |

I use these to visit academic papers, GitHub repos, documentation sites, and extract information.

### 2. **File Search** (`search_files`)
- Search inside file contents (like `grep`)
- Find files by name pattern (like `find`)
- Used to search the existing repository

### 3. **File Reading** (`read_file`)
- Read any file with pagination
- Line numbers for reference
- Handles large files with offset/limit

### 4. **File Writing** (`write_file` / `patch`)
- `write_file` — create or overwrite files
- `patch` — targeted find-and-replace edits

### 5. **Terminal** (`terminal`)
- Run shell commands
- Run Python scripts
- Check git status, line counts, etc.

### 6. **Delegate to Subagents** (`delegate_task`)
- Spawn independent agents for parallel research
- Each gets isolated context
- Used when research has multiple independent topics

### 7. **Academic Paper Search** (`skill_view` for arxiv)
- There's an arxiv skill for searching papers

---

## Research Process

For this robotics repository, the typical workflow was:

```
1. Plan structure
   → Decide what topics to cover

2. Web research (per topic)
   → Browse relevant sites: arxiv.org, github.com, official docs
   → Extract: algorithms, GitHub links, papers, specs

3. Synthesize into structured markdown
   → Tables, code snippets, citations
   → Cross-link to related docs

4. Update README
   → Add new file to index

5. Delegate for parallel topics
   → Research multiple areas simultaneously
```

### Example: Medical Robotics Research
```
1. browser_navigate → aurishealth.com (Monarch system)
2. browser_snapshot → Extract specs
3. browser_navigate → da Vinci research
4. Read existing hri.md, control_theory.md for cross-references
5. write_file → medical_robotics.md
6. patch → README.md to add entry
```

### Example: Behavior Trees Research
```
1. search_files → Check if planning.md already covered BT
2. browser_navigate → BehaviorTree.CPP GitHub
3. browser_snapshot → Extract API, examples
4. browser_navigate → py_trees, ROSPlan
5. write_file → behaviour_trees_planning.md
6. patch → README.md
```

---

## What I Don't Have

| Limitation | Impact |
|------------|--------|
| **No real-time search engine** | I browse specific URLs, not search Google's index |
| **No direct arXiv API access** | Use arxiv skill or browse arxiv.org |
| **No internet for some sites** | Some sites may block bots |
| **Context window limits** | Large repos require pagination |

---

## Skills Available for Research

| Skill | Use |
|-------|-----|
| `arxiv` | Search academic papers |
| `structured-research-repository` | Build research docs like this one |
| `blogwatcher` | Monitor RSS/Atom feeds |
| `webhook-subscriptions` | Event-driven updates |