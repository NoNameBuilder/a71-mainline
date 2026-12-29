// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal schedtune cgroup controller stub.
 *
 * Android's init mounts the schedtune v1 controller and writes
 * schedtune.boost / schedtune.prefer_idle for its task profiles.  Mainline
 * does not have the Android schedtune scheduler integration, so expose the
 * cgroup interface as a no-op so init's task profile setup succeeds.
 */
#include <linux/cgroup.h>
#include <linux/slab.h>

struct schedtune_css {
	struct cgroup_subsys_state css;
	s64 boost;
	s64 prefer_idle;
	s64 util_min;
	s64 util_max;
};

static struct schedtune_css *css_to_st(struct cgroup_subsys_state *css)
{
	return container_of(css, struct schedtune_css, css);
}

static struct cgroup_subsys_state *
schedtune_css_alloc(struct cgroup_subsys_state *parent_css)
{
	struct schedtune_css *st;

	st = kzalloc(sizeof(*st), GFP_KERNEL);
	if (!st)
		return ERR_PTR(-ENOMEM);

	return &st->css;
}

static void schedtune_css_free(struct cgroup_subsys_state *css)
{
	kfree(css_to_st(css));
}

static u64 schedtune_boost_read(struct cgroup_subsys_state *css,
				struct cftype *cft)
{
	return css_to_st(css)->boost;
}

static int schedtune_boost_write(struct cgroup_subsys_state *css,
				 struct cftype *cft, u64 val)
{
	if (val > 100)
		val = 100;
	css_to_st(css)->boost = val;
	return 0;
}

static u64 schedtune_prefer_idle_read(struct cgroup_subsys_state *css,
				      struct cftype *cft)
{
	return css_to_st(css)->prefer_idle;
}

static int schedtune_prefer_idle_write(struct cgroup_subsys_state *css,
				       struct cftype *cft, u64 val)
{
	css_to_st(css)->prefer_idle = !!val;
	return 0;
}

static u64 schedtune_util_min_read(struct cgroup_subsys_state *css,
				   struct cftype *cft)
{
	return css_to_st(css)->util_min;
}

static int schedtune_util_min_write(struct cgroup_subsys_state *css,
				    struct cftype *cft, u64 val)
{
	css_to_st(css)->util_min = val;
	return 0;
}

static u64 schedtune_util_max_read(struct cgroup_subsys_state *css,
				   struct cftype *cft)
{
	return css_to_st(css)->util_max;
}

static int schedtune_util_max_write(struct cgroup_subsys_state *css,
				    struct cftype *cft, u64 val)
{
	css_to_st(css)->util_max = val;
	return 0;
}

static struct cftype schedtune_files[] = {
	{
		.name = "boost",
		.read_u64 = schedtune_boost_read,
		.write_u64 = schedtune_boost_write,
	},
	{
		.name = "prefer_idle",
		.read_u64 = schedtune_prefer_idle_read,
		.write_u64 = schedtune_prefer_idle_write,
	},
	{
		.name = "util_min",
		.read_u64 = schedtune_util_min_read,
		.write_u64 = schedtune_util_min_write,
	},
	{
		.name = "util_max",
		.read_u64 = schedtune_util_max_read,
		.write_u64 = schedtune_util_max_write,
	},
	{ }	/* terminate */
};

struct cgroup_subsys schedtune_cgrp_subsys = {
	.css_alloc	= schedtune_css_alloc,
	.css_free	= schedtune_css_free,
	.legacy_cftypes	= schedtune_files,
};
