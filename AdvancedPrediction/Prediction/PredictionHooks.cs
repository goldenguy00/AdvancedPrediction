namespace AdvancedPrediction.Prediction
{
    public class PredictionHooks
    {
        public static void Init()
        {
            On.RoR2.CharacterAI.BaseAI.FindEnemyHurtBox += (orig, self, maxDist, _, filterByLoS) => orig(self, maxDist, true/*360*/, filterByLoS);

            // Every projectile goes through here, so this covers vanilla and modded enemies alike
            // instead of per-state IL hooks that break whenever a state's code changes.
            On.RoR2.Projectile.ProjectileManager.FireProjectile_FireProjectileInfo += (orig, self, fireProjectileInfo) =>
            {
                PredictionUtils.PredictProjectile(ref fireProjectileInfo);
                orig(self, fireProjectileInfo);
            };
        }
    }
}
