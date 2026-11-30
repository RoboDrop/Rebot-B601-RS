#!/bin/zsh
cd "${0:A:h}" || exit 1
review_args=()
if [[ -f image_analysis/annotations/robot-photo-review-v2.json ]]; then
  review_args=(--review image_analysis/annotations/robot-photo-review-v2.json)
elif [[ -f robot-photo-review-2.json ]]; then
  review_args=(--review robot-photo-review-2.json)
elif [[ -f image_analysis/annotations/robot-photo-review.json ]]; then
  review_args=(--review image_analysis/annotations/robot-photo-review.json)
fi
exec .runtime/image-analysis-venv/bin/python scripts/image_analysis/annotate.py image_analysis/joints "${review_args[@]}"
