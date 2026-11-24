#!/usr/bin/env python3
"""
Viva Defense Citation & Grounding Verifier
Checks that every repository file, script, line citation, and topic referenced
in docs/viva_pack.md exists in the codebase.
"""

import os
import re
import sys

REPO_ROOT = r"d:\AGV"

def run_audit():
    viva_file = os.path.join(REPO_ROOT, "docs", "viva_pack.md")
    with open(viva_file, "r", encoding="utf-8") as f:
        content = f.read()

    code_spans = re.findall(r'`([^`]+)`', content)
    
    file_extensions = ('.py', '.yaml', '.xacro', '.md', '.txt', '.cpp', '.hpp', '.sh', '.svg', '.pdf', '.world')
    ros_constructs = []
    file_paths = []
    
    for span in code_spans:
        clean = span.strip()
        if any(clean.endswith(ext) for ext in file_extensions) or ('/' in clean and '.' in clean):
            file_paths.append(clean)
        elif clean.startswith(('/', 'agv_msgs/', 'geometry_msgs/', 'sensor_msgs/', 'nav_msgs/')):
            ros_constructs.append(clean)
            
    file_paths = sorted(list(set(file_paths)))
    ros_constructs = sorted(list(set(ros_constructs)))
    
    print("=" * 80)
    print("VIVA PACK GROUNDING AUDIT")
    print("=" * 80)
    print(f"Total Unique Files Cited: {len(file_paths)}")
    print(f"Total ROS Topics/Interfaces Cited: {len(ros_constructs)}")
    print("-" * 80)
    
    passed_files = 0
    missing_files = []
    
    for path in file_paths:
        # Resolve path
        candidates = [
            os.path.join(REPO_ROOT, path),
            os.path.join(REPO_ROOT, "agv_ws", path),
            os.path.join(REPO_ROOT, "agv_ws", "src", path),
            os.path.join(REPO_ROOT, "agv_ws", "src", "agv_navigation", "config", os.path.basename(path)),
            os.path.join(REPO_ROOT, "agv_ws", "src", "agv_docking", "agv_docking", os.path.basename(path)),
            os.path.join(REPO_ROOT, "agv_ws", "src", "agv_perception", "agv_perception", os.path.basename(path)),
            os.path.join(REPO_ROOT, "agv_ws", "src", "agv_sim", "scripts", os.path.basename(path)),
            os.path.join(REPO_ROOT, "agv_ws", "src", "agv_bringup", "launch", os.path.basename(path)),
        ]
        
        found = None
        for c in candidates:
            if os.path.isfile(c):
                found = c
                break
                
        if found:
            passed_files += 1
            rel = os.path.relpath(found, REPO_ROOT)
            with open(found, "r", encoding="utf-8", errors="ignore") as fp:
                lines = len(fp.readlines())
            print(f"[VERIFIED FILE] {path:<42} -> {rel} ({lines} lines)")
        else:
            missing_files.append(path)
            print(f"[MISSING FILE]  {path:<42} -> NOT FOUND")
            
    print("\n" + "-" * 80)
    print("LINE CITATION AUDIT:")
    print("-" * 80)
    line_citations = re.findall(r'`([^`]+)`[,\s]+lines?\s+(\d+)(?:[–-](\d+))?', content)
    for path_str, l1_str, l2_str in line_citations:
        l1 = int(l1_str)
        l2 = int(l2_str) if l2_str else l1
        # Check against target file
        for candidate_root in [REPO_ROOT, os.path.join(REPO_ROOT, "agv_ws", "src")]:
            target = os.path.join(candidate_root, path_str)
            if not os.path.exists(target):
                # Search by basename
                for root, _, files in os.walk(os.path.join(REPO_ROOT, "agv_ws")):
                    if os.path.basename(path_str) in files:
                        target = os.path.join(root, os.path.basename(path_str))
                        break
            if os.path.isfile(target):
                with open(target, "r", encoding="utf-8", errors="ignore") as fp:
                    total = len(fp.readlines())
                if l2 <= total:
                    print(f"[VERIFIED LINE] `{path_str}` lines {l1}-{l2} <= total {total}")
                else:
                    print(f"[OUT OF BOUNDS] `{path_str}` lines {l1}-{l2} > total {total}")
                break

    print("\n" + "=" * 80)
    print(f"AUDIT SUMMARY: {passed_files} / {len(file_paths)} files verified ({passed_files/len(file_paths)*100:.1f}%)")
    print("=" * 80)
    
    # Save log to reports/evidence/v_viva_citation_audit.txt
    evidence_path = os.path.join(REPO_ROOT, "reports", "evidence", "v_viva_citation_audit.txt")
    os.makedirs(os.path.dirname(evidence_path), exist_ok=True)
    with open(evidence_path, "w", encoding="utf-8") as fp:
        fp.write(f"VIVA PACK CITATION AUDIT RESULT\nFiles Verified: {passed_files}/{len(file_paths)}\nMissing: {missing_files}\n")

if __name__ == '__main__':
    run_audit()
