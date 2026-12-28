// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek camera pipeline core.
 *
 * The pipeline is a chain of subdevices described by the device tree graph: the sensor on its
 * I2C bus, the CSI-2 receiver (SENINF) and the capture engine (CAMSV). A media device has to
 * own all of them for the links to exist, and exactly one v4l2 device registers them; this
 * driver is that owner. The per-SoC drivers find it through the "mediatek,cam" phandle of
 * their device tree node.
 *
 * Links are created from the graph: the receiver's sink endpoint names the sensor endpoint it
 * is wired to, and its source endpoint names the engine. Nothing about a particular board is
 * in this file - the graphs are the board's.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <media/v4l2-async.h>
#include <media/v4l2-mc.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "mtk_cam_core.h"

struct mtk_cam_core *mtk_cam_core_get(struct device *dev)
{
	struct mtk_cam_core *cam = NULL;
	struct platform_device *pdev;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "mediatek,cam", 0);
	if (!np)
		return NULL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return NULL;

	/* Refuse a half-initialized supplier. Detach consumers before it. */
	if (device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER) &&
	    device_trylock(&pdev->dev)) {
		if (device_is_bound(&pdev->dev))
			cam = platform_get_drvdata(pdev);
		device_unlock(&pdev->dev);
	}
	put_device(&pdev->dev);
	return cam;
}
EXPORT_SYMBOL_GPL(mtk_cam_core_get);

void mtk_cam_core_put(struct mtk_cam_core *cam)
{
	(void)cam;
}
EXPORT_SYMBOL_GPL(mtk_cam_core_put);

/*
 * A pipeline entity bound. Links are made per entity, from the source side, so that an absent
 * neighbour costs only its own link:
 *
 *  - for each of this entity's *sink* pads, the firmware endpoint that pad is wired to names the
 *    entity that feeds it; that entity is the source and this pad the destination, which is
 *    exactly `v4l2_create_fwnode_links_to_pad(source_sd, sink_pad, flags)`;
 *  - register the nodes that have arrived even if an optional sensor is absent.
 */
static struct v4l2_subdev *cam_subdev_by_node(struct mtk_cam_core *cam,
					      struct device_node *np)
{
	unsigned int i;

	if (!np)
		return NULL;

	for (i = 0; i < cam->n_entities; i++)
		if (cam->entities[i].np == np)
			return cam->entities[i].sd;

	return NULL;
}

/*
 * The node this entity's pad @pad is wired to, as a referenced remote endpoint.
 * Pad numbering follows the ports: pad N is port N of the entity's node, whether the node spells
 * it as one "port" or as "ports/port@N" (of_graph_get_port_by_id() handles both).
 */
static struct device_node *cam_pad_remote_of(struct device_node *np, unsigned int pad)
{
	struct device_node *port, *ep, *remote;

	port = of_graph_get_port_by_id(np, pad);
	if (!port)
		return NULL;

	ep = of_get_child_by_name(port, "endpoint");
	of_node_put(port);
	if (!ep)
		return NULL;

	remote = of_graph_get_remote_endpoint(ep);
	of_node_put(ep);

	return remote;
}

/*
 * Make every link whose two ends are registered by now, skipping the ones already there. Called
 * from each .bound(), so the last arrival completes the graph whatever the bind order is.
 */
static int mtk_cam_core_make_links(struct mtk_cam_core *cam)
{
	unsigned int i;

	for (i = 0; i < cam->n_entities; i++) {
		struct v4l2_subdev *sd = cam->entities[i].sd;
		unsigned int p;

		for (p = 0; p < sd->entity.num_pads; p++) {
			struct media_pad *pad = &sd->entity.pads[p];
			struct device_node *remote, *np;
			struct v4l2_subdev *src;
			int ret, src_pad;
			u32 flags;

			if (!(pad->flags & MEDIA_PAD_FL_SINK))
				continue;
			remote = cam_pad_remote_of(sd->dev->of_node, p);
			if (!remote)
				continue;

			np = of_graph_get_port_parent(remote);
			src = cam_subdev_by_node(cam, np);
			of_node_put(np);
			if (!src) {
				of_node_put(remote);
				continue;
			}
			src_pad = media_entity_get_fwnode_pad(&src->entity,
							      of_fwnode_handle(remote),
							      MEDIA_PAD_FL_SOURCE);
			of_node_put(remote);
			if (src_pad < 0)
				return src_pad;
			if (media_entity_find_link(&src->entity.pads[src_pad], pad))
				continue;

			flags = src->entity.function == MEDIA_ENT_F_CAM_SENSOR ? 0 :
				MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE;
			ret = media_create_pad_link(&src->entity, src_pad, &sd->entity, p, flags);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static void mtk_cam_core_unbind(struct v4l2_async_notifier *notifier,
				struct v4l2_subdev *sd,
				struct v4l2_async_connection *asc)
{
	struct mtk_cam_core *cam = container_of(notifier, struct mtk_cam_core, notifier);
	unsigned int i;

	for (i = 0; i < cam->n_entities; i++) {
		if (cam->entities[i].sd != sd)
			continue;
		cam->n_entities--;
		cam->entities[i] = cam->entities[cam->n_entities];
		cam->entities[cam->n_entities].sd = NULL;
		cam->entities[cam->n_entities].np = NULL;
		return;
	}
}

static int mtk_cam_core_bound(struct v4l2_async_notifier *notifier,
			      struct v4l2_subdev *sd,
			      struct v4l2_async_connection *asc)
{
	struct mtk_cam_core *cam = container_of(notifier, struct mtk_cam_core, notifier);
	unsigned int i = cam->n_entities;
	int ret;

	if (!sd->dev || !sd->dev->of_node)
		return -EINVAL;
	if (i >= ARRAY_SIZE(cam->entities))
		return -ENOSPC;
	if (cam_subdev_by_node(cam, sd->dev->of_node))
		return -EEXIST;

	cam->entities[i].sd = sd;
	cam->entities[i].np = sd->dev->of_node;
	cam->n_entities++;
	ret = mtk_cam_core_make_links(cam);
	if (!ret)
		ret = v4l2_device_register_subdev_nodes(&cam->v4l2_dev);
	if (ret)
		mtk_cam_core_unbind(notifier, sd, asc);
	return ret;
}

static const struct v4l2_async_notifier_operations mtk_cam_core_nf_ops = {
	.bound = mtk_cam_core_bound,
	.unbind = mtk_cam_core_unbind,
};

static const struct of_device_id mtk_cam_core_async_matches[] = {
	{ .compatible = "sony,imx355" },
	{ .compatible = "ovti,ov13b10" },
	{ .compatible = "ovti,ov64b40" },
	{ .compatible = "mediatek,mt6785-seninf" },
	{ .compatible = "mediatek,mt6785-camsv" },
	{ /* sentinel */ }
};

/* The links are made by the notifier; nothing to walk here. */
int mtk_cam_core_link(struct mtk_cam_core *cam)
{
	return cam ? 0 : -ENODEV;
}
EXPORT_SYMBOL_GPL(mtk_cam_core_link);

static int mtk_cam_core_probe(struct platform_device *pdev)
{
	struct mtk_cam_core *cam;
	unsigned int i, n_matches = 0;
	int ret;

	cam = devm_kzalloc(&pdev->dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->dev = &pdev->dev;

	cam->v4l2_dev.dev = &pdev->dev;
	strscpy(cam->v4l2_dev.name, "mtk-cam", sizeof(cam->v4l2_dev.name));
	ret = v4l2_device_register(&pdev->dev, &cam->v4l2_dev);
	if (ret)
		return ret;

	cam->mdev.dev = &pdev->dev;
	strscpy(cam->mdev.model, "mtk-cam", sizeof(cam->mdev.model));
	cam->v4l2_dev.mdev = &cam->mdev;
	media_device_init(&cam->mdev);

	ret = media_device_register(&cam->mdev);
	if (ret)
		goto err_v4l2;

	platform_set_drvdata(pdev, cam);

	v4l2_async_nf_init(&cam->notifier, &cam->v4l2_dev);
	cam->notifier.ops = &mtk_cam_core_nf_ops;

	/* Watch every camera entity of the SoC: the sensors, the receiver and the engine. */
	for (i = 0; i < ARRAY_SIZE(mtk_cam_core_async_matches) - 1; i++) {
		struct device_node *np;

		for_each_compatible_node(np, NULL, mtk_cam_core_async_matches[i].compatible) {
			struct v4l2_async_connection *asc;

			if (!of_device_is_available(np))
				continue;
			asc = v4l2_async_nf_add_fwnode(&cam->notifier,
						       of_fwnode_handle(np),
						       struct v4l2_async_connection);
			if (IS_ERR(asc)) {
				of_node_put(np);
				ret = PTR_ERR(asc);
				goto err_nf;
			}
			n_matches++;
		}
	}

	dev_info(cam->dev, "notifier watching %u camera entities\n", n_matches);

	ret = v4l2_async_nf_register(&cam->notifier);
	if (ret)
		goto err_nf;

	dev_info(&pdev->dev, "camera pipeline core registered\n");

	return 0;

err_nf:
	v4l2_async_nf_cleanup(&cam->notifier);
	media_device_unregister(&cam->mdev);
err_v4l2:
	v4l2_device_unregister(&cam->v4l2_dev);
	media_device_cleanup(&cam->mdev);

	return ret;
}

static void mtk_cam_core_remove(struct platform_device *pdev)
{
	struct mtk_cam_core *cam = platform_get_drvdata(pdev);

	v4l2_async_nf_unregister(&cam->notifier);
	v4l2_async_nf_cleanup(&cam->notifier);
	media_device_unregister(&cam->mdev);
	v4l2_device_unregister(&cam->v4l2_dev);
	media_device_cleanup(&cam->mdev);
}

static const struct of_device_id mtk_cam_core_of_ids[] = {
	{ .compatible = "mediatek,mt6785-cam" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_cam_core_of_ids);

static struct platform_driver mtk_cam_core_driver = {
	.probe = mtk_cam_core_probe,
	.remove = mtk_cam_core_remove,
	.driver = {
		.name = "mtk-cam-core",
		.of_match_table = mtk_cam_core_of_ids,
	},
};
module_platform_driver(mtk_cam_core_driver);

MODULE_DESCRIPTION("MediaTek camera pipeline core");
MODULE_LICENSE("GPL");
