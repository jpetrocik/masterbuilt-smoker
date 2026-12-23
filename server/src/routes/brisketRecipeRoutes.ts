// server/src/routes/brisketRecipeRoutes.ts
import { Router } from 'express';
import { handleStartBrisketRecipe, handleStopBrisketRecipe, handleGetBrisketRecipeStatus } from '../controllers/brisketRecipeController';

const router = Router();

/**
 * @swagger
 * components:
 *   schemas:
 *     BrisketRecipeResult:
 *       type: object
 *       properties:
 *         success:
 *           type: boolean
 *         message:
 *           type: string
 *     BrisketRecipeError:
 *       type: object
 *       properties:
 *         error:
 *           type: string
 *     BrisketRecipeState:
 *       type: object
 *       properties:
 *         active:
 *           type: boolean
 *         phase:
 *           type: string
 *           enum: [cooking, wrapped, resting, finished]
 *           description: Descriptive label of the cook's progress.
 *         cumulativeCollagenPercent:
 *           type: number
 *           description: Collagen rendered so far, in percent.
 *         lastSampleTimestamp:
 *           type: number
 *           description: Time of the last collagen sample, in ms since the epoch.
 *         wrappedNotified:
 *           type: boolean
 *         restingNotified:
 *           type: boolean
 *         finishedNotified:
 *           type: boolean
 *     BrisketRecipeInactive:
 *       type: object
 *       properties:
 *         active:
 *           type: boolean
 *           enum: [false]
 *         message:
 *           type: string
 */

/**
 * @swagger
 * /api/recipe/brisket/{smokerId}/start:
 *   post:
 *     summary: Start the brisket recipe
 *     description: Sends the starting pit target and probe 1 target to the smoker, then tracks collagen rendering on probe 1.
 *     parameters:
 *       - in: path
 *         name: smokerId
 *         required: true
 *         schema:
 *           type: string
 *     responses:
 *       200:
 *         description: The recipe started.
 *         content:
 *           application/json:
 *             schema:
 *               $ref: '#/components/schemas/BrisketRecipeResult'
 *       404:
 *         description: The server doesn't know this smoker.
 *         content:
 *           application/json:
 *             schema:
 *               $ref: '#/components/schemas/BrisketRecipeError'
 *       409:
 *         description: A recipe is already active for this smoker; it is left as it is.
 *         content:
 *           application/json:
 *             schema:
 *               $ref: '#/components/schemas/BrisketRecipeError'
 *       503:
 *         description: The smoker is offline, or MQTT is disconnected so the targets could not be sent.
 *         content:
 *           application/json:
 *             schema:
 *               $ref: '#/components/schemas/BrisketRecipeError'
 */
router.post('/:smokerId/start', handleStartBrisketRecipe);

/**
 * @swagger
 * /api/recipe/brisket/{smokerId}/stop:
 *   post:
 *     summary: Stop the brisket recipe
 *     description: Stops tracking the recipe. The smoker's targets are left as they are. Succeeds when no recipe is active.
 *     parameters:
 *       - in: path
 *         name: smokerId
 *         required: true
 *         schema:
 *           type: string
 *     responses:
 *       200:
 *         description: No recipe is active for this smoker any more.
 *         content:
 *           application/json:
 *             schema:
 *               $ref: '#/components/schemas/BrisketRecipeResult'
 */
router.post('/:smokerId/stop', handleStopBrisketRecipe);

/**
 * @swagger
 * /api/recipe/brisket/{smokerId}/status:
 *   get:
 *     summary: Get the brisket recipe status
 *     parameters:
 *       - in: path
 *         name: smokerId
 *         required: true
 *         schema:
 *           type: string
 *     responses:
 *       200:
 *         description: The recipe state, or active false when no recipe is active.
 *         content:
 *           application/json:
 *             schema:
 *               oneOf:
 *                 - $ref: '#/components/schemas/BrisketRecipeState'
 *                 - $ref: '#/components/schemas/BrisketRecipeInactive'
 */
router.get('/:smokerId/status', handleGetBrisketRecipeStatus);

export default router;
