#include "nearby.h"
#include "scene.h"

/* Set to an obviously invalid number so indexing will immediately crash. */
#define NULL_NODE -2147483648

/* To avoid allocations, a static array of nodes is used. This determines
   the maximum number of nodes that will ever be used (2n-1). */
#define MAX_NODES (UNIQUE_MESHES * MAX_OBJECTS_PER_MESH) * 2 - 1
#define NODE_IS_LEAF(node) ((node)->left == NULL_NODE)
#define NODEOF(id) (bvh.nodes[id])

/* The node AABBs are slightly larger than their target object. */
#define AABB_MARGIN 0.2f
/* The node AABBs are also expanded slightly in the direction of movement. */
#define EXPAND_SCALE 5.0f

typedef struct { vec3 min, max; } p_aabb;

typedef struct
{
	p_aabb box;
	p_object *objof;
	int parent, left, right;
} p_node;

typedef struct
{
	p_node nodes[MAX_NODES];
	int root, free_list;
} p_bvh;

static p_bvh bvh = { .root = NULL_NODE, .free_list = 0 };

/* Get the AABB of obj - the min and max positions of the cube that would fully encapsulate obj.
   Cannot simply use half-extents since a rotated cube takes up more space than that. */
static p_aabb object_aabb(p_object *obj)
{
	mat3 rotmat = quattomat3(obj->rotation);
	vec3 worldhalf = vmul(mat3v(vabs(rotmat.v[0]), vabs(rotmat.v[1]), vabs(rotmat.v[2])), vmul(vabs(obj->scale), 0.5f));
	return (p_aabb){ vsub(obj->position, worldhalf), vadd(obj->position, worldhalf) };
}
/* Cube surface area calculation of AABB. */
static float aabb_surface_area(p_aabb aabb)
{
	vec3 d = vsub(aabb.max, aabb.min);
	return 2.0f * (d.x * d.y + d.y * d.z + d.z * d.x);
}
/* Determine whether a and b overlap in any way. */
static int aabb_overlap(p_aabb a, p_aabb b)
{
	return (a.min.x < b.max.x && a.max.x > b.min.x) &&
		(a.min.y < b.max.y && a.max.y > b.min.y) &&
		(a.min.z < b.max.z && a.max.z > b.min.z);
}
/* Determine whether inner is fully inside outer. */
static int aabb_contains(p_aabb outer, p_aabb inner)
{
	return (outer.min.x <= inner.min.x && outer.max.x >= inner.max.x) &&
		(outer.min.y <= inner.min.y && outer.max.y >= inner.max.y) &&
		(outer.min.z <= inner.min.z && outer.max.z >= inner.max.z);
}
/* Returns an AABB that would encapsulate both AABBs. */
static p_aabb aabb_combine(p_aabb a, p_aabb b)
{
	return (p_aabb){
		vec3(vmin(a.min.x, b.min.x), vmin(a.min.y, b.min.y), vmin(a.min.z, b.min.z)),
		vec3(vmax(a.max.x, b.max.x), vmax(a.max.y, b.max.y), vmax(a.max.z, b.max.z))
	};
}
/* Expand the AABB by the expansion margin. This is used
   so we don't have to recalculate the node AABBs everytime an object
   moves a tiny bit. */
static p_aabb aabb_expand(p_aabb aabb)
{
	vec3 expand = vec3(AABB_MARGIN, AABB_MARGIN, AABB_MARGIN);
	return (p_aabb){ vsub(aabb.min, expand), vadd(aabb.max, expand) };
}

static void bvh_clear(void)
{
	bvh.root = NULL_NODE;
	bvh.free_list = 0;

	for (int i = 0; i < MAX_NODES; ++i) {
		p_node *n = &NODEOF(i);
		n->parent = i + 1;
		n->left = n->right = NULL_NODE;
	}

	bvh.nodes[MAX_NODES - 1].parent = NULL_NODE;
}

static int bvh_new_node(void)
{
	int node = bvh.free_list;
	p_node *n = &NODEOF(node);
	bvh.free_list = n->parent;
	n->left = n->right = NULL_NODE;
	n->objof = NULL;
	return node;
}

static void bvh_free(int node)
{
	p_node *n = &NODEOF(node);
	n->left = n->right = NULL_NODE;
	n->parent = bvh.free_list;
	bvh.free_list = node;
}

/* If a node is removed or the AABB is changed, the AABBs of the
   parent nodes need to be updated. */
static void bvh_refit(int id)
{
	while (id != NULL_NODE) {
		p_node *n = &NODEOF(id);
		NODEOF(id).box = aabb_combine(NODEOF(n->left).box, NODEOF(n->right).box);
		id = n->parent;
	}
}

static void bvh_remove(int leaf)
{
	if (bvh.root == leaf) {
		bvh.root = NULL_NODE;
		return;
	}

	/* We can't have the parent node just have one child (leaf node's sibling).
	   So, instead we replace the parent with this leaf's sibling. */

	int parent_id = NODEOF(leaf).parent;
	p_node *parent = &NODEOF(parent_id);

	/* Grandparent node can be NULL if the parent is the root. Avoid NULL_NODE indexing if so. */
	int gparent_id = parent->parent;
	p_node *gparent = gparent_id == NULL_NODE ? NULL : &NODEOF(gparent_id);

	/* Sibling is the left/right node of the parent, whichever doesn't point to this leaf. */
	int sibling_id = parent->left == leaf ? parent->right : parent->left;
	p_node *sibling = &NODEOF(sibling_id);

	/* If the leaf node's parent is the root, then just replace the root
	   with the leaf's sibling. Otherwise do what was said above. */
	if (gparent_id != NULL_NODE) {
		if (gparent->left == parent_id) gparent->left = sibling_id;
		else gparent->right = sibling_id;
		sibling->parent = gparent_id;
		bvh_free(parent_id);
		bvh_refit(gparent_id);
	} else {
		bvh.root = sibling_id;
		sibling->parent = NULL_NODE;
		bvh_free(parent_id);
	}
}

static void bvh_insert(int leaf_id)
{
	p_node *leaf = &NODEOF(leaf_id);

	if (bvh.root == NULL_NODE) {
		bvh.root = leaf_id;
		leaf->parent = NULL_NODE;
		return;
	}

	/* Start search from root node. */
	p_aabb leaf_box = leaf->box;
	int target_id = bvh.root;
	p_node *target = &NODEOF(target_id);

	while (!NODE_IS_LEAF(target)) {
		p_node *left = &NODEOF(target->left), *right = &NODEOF(target->right);

		/* Area values of target and combined leaf-target AABBs. */
		float area = aabb_surface_area(target->box);
		p_aabb combined = aabb_combine(leaf_box, target->box);
		float combined_area = aabb_surface_area(combined);

		/* Determine the 'cost' of becoming a child of the current target node. */
		float cost = 2.0f * combined_area;
		float inheritance_cost = 2.0f * (combined_area - area);

		/* Determine the cost of becoming a child of the left node. */
		float left_cost;
		if (NODE_IS_LEAF(left)) left_cost = aabb_surface_area(aabb_combine(leaf_box, left->box)) + inheritance_cost;
		else left_cost = (aabb_surface_area(aabb_combine(leaf_box, left->box)) - aabb_surface_area(left->box)) + inheritance_cost;

		/* Likewise for right node. */
		float right_cost;
		if (NODE_IS_LEAF(right)) right_cost = aabb_surface_area(aabb_combine(leaf_box, right->box)) + inheritance_cost;
		else right_cost = (aabb_surface_area(aabb_combine(leaf_box, right->box)) - aabb_surface_area(right->box)) + inheritance_cost;

		/* If it is cheap enough, set the new target to either the left or right
		   nodes of the current target and repeat from there until we reach a leaf. */
		if (cost < left_cost && cost < right_cost) break;
		target_id = (left_cost < right_cost) ? target->left : target->right;
		target = &NODEOF(target_id);
	}

	/* To add this node, we replace the target/leaf node found to be the cheapest
	   with a new 'parent' node which points to the original target and the given leaf to insert.
	   The new parent node's parent is the target's original parent (oparent). */

	int sibling_id = target_id, oparent_id = target->parent, nparent_id = bvh_new_node();

	p_node *sibling = &NODEOF(target_id);
	p_node *nparent = &NODEOF(nparent_id);

	nparent->parent = oparent_id;
	nparent->box = aabb_combine(leaf_box, sibling->box);
	nparent->left = sibling_id;
	nparent->right = leaf_id;

	sibling->parent = nparent_id;
	leaf->parent = nparent_id;

	if (oparent_id != NULL_NODE) {
		p_node *oparent = &NODEOF(oparent_id);
		if (oparent->left == sibling_id) oparent->left = nparent_id;
		else oparent->right = nparent_id;
	} else bvh.root = nparent_id;

	/* Recalculate AABBs of new parent and above since a new node was added
	   which may go outside existing parent AABBs. */
	bvh_refit(nparent_id);
}

void bvh_init(void) { bvh_clear(); }
void bvh_deinit(void) { bvh_clear(); }

int bvh_add_object(p_object *obj)
{
	int leaf = bvh_new_node();
	p_node *n = &NODEOF(leaf);
	n->box = aabb_expand(object_aabb(obj));
	n->left = n->right = NULL_NODE;
	n->objof = obj;
	bvh_insert(leaf);
	return leaf;
}

void bvh_update_object(p_object *obj, vec3 displacement)
{
	if (obj->bvh_id == NULL_NODE) return;

	/* If the node AABB still fully contains the object's actual AABB, there is nothing to be done. */
	p_aabb now_aabb = object_aabb(obj);
	if (aabb_contains(bvh.nodes[obj->bvh_id].box, now_aabb)) return;

	/* Remove it, since the object could have been moved or scaled
	   arbitrarily which could throw off the tree's balance completely.
	   It will be readded at the end using the insert's cost search behaviour. */
	bvh_remove(obj->bvh_id);

	/* Expand the actual AABB to act as the node's new AABB. */
	p_aabb expanded = aabb_expand(now_aabb);
	/* Also expand it in the direction of movement to essentially predict where the object's
	   AABB will move towards, to further decrease the number of tree AABB updates. */
	vec3 d = vmul(displacement, EXPAND_SCALE);
	if (d.x < 0.0f) expanded.min.x += d.x; else expanded.max.x += d.x;
	if (d.y < 0.0f) expanded.min.y += d.y; else expanded.max.y += d.y;
	if (d.z < 0.0f) expanded.min.z += d.z; else expanded.max.z += d.z;

	/* Readd the updated AABB in a location of least cost/best balance. */
	bvh.nodes[obj->bvh_id].box = expanded;
	bvh_insert(obj->bvh_id);
}

void bvh_get_nearby(p_object *obj, p_nearby *res)
{
	res->count = 0;
	if (bvh.root == NULL_NODE) return;

	p_aabb obj_aabb = object_aabb(obj);

	/* Use a stack to store the nodes to traverse without recursion. */
#define NEARBY_STACK_MAX 256
	int stack[NEARBY_STACK_MAX], current = 0;
	stack[current++] = bvh.root;

	while (current > 0) {
		p_node *ntest = &bvh.nodes[stack[--current]];
		if (ntest->objof == obj || !aabb_overlap(ntest->box, obj_aabb)) continue;

		/* If this is a leaf node, add the object to the nearby list. */
		if (NODE_IS_LEAF(ntest)) {
			res->objs[res->count++] = ntest->objof;
			if (res->count >= COLLISION_CHECK_MAX) return;
		} else {
			/* Otherwise, traverse the node's children. */
			if (current > NEARBY_STACK_MAX - 2) continue;
			stack[current++] = ntest->left; // TODO: still add one more leaf if possible
			stack[current++] = ntest->right;
		}
	}
}

static void bvh_debug_draw_inner(void *node_p, int depth)
{
	/* Unique cols for different BVH depth levels.
	   Repeats at the end using mod. */
	static const vec3 colcycles[] = {
		vec3(1.0f, 1.0f, 1.0f),
		vec3(1.0f, 0.0f, 0.0f),
		vec3(0.0f, 1.0f, 0.0f),
		vec3(0.0f, 0.0f, 1.0f),
		vec3(1.0f, 1.0f, 0.0f),
		vec3(0.0f, 1.0f, 1.0f),
		vec3(1.0f, 0.0f, 1.0f),
	};

	/* Draw the bounding box of the current node and recurse for any children. */
	p_node *p = node_p;
	scene_debug_cube(p->box.min, p->box.max, colcycles[depth % (sizeof colcycles / sizeof *colcycles)]);
	if (p->left != NULL_NODE) bvh_debug_draw_inner(&NODEOF(p->left), depth + 1);
	if (p->right != NULL_NODE) bvh_debug_draw_inner(&NODEOF(p->right), depth + 1);
}

void bvh_debug_draw(void)
{
	bvh_debug_draw_inner(&NODEOF(bvh.root), 0);
}

